#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
main_state_relaxed_wait_target.py

针对当前联调策略的状态机版本：
1. 上电后 IDLE：持续发布 STOP，保证底盘静止；
2. 下发任务后进入 NAV_TO_TAG；
3. 如果还没有第一次识别到目标牌：不发布 /nav_cmd 运动命令，也不发布 STOP，保持等待；
4. 第一次识别到目标牌后，才开始发布 MICRO_LEFT / MICRO_RIGHT / MICRO_FORWARD；
5. 运动过程中如果丢失目标牌：发布 STOP，防止旧运动继续；
6. 到达目标后 WAIT_CONFIRM，确认后切换 target_id=0，进入 RETURN_HOME；
7. RETURN_HOME 同理：没看到 home 牌前不启动，看到后使用 MICRO_* 微动作返回；
8. SAFE_STOP / WAIT_CONFIRM / DELIVERY_DONE 等安全状态持续发布 STOP。

注意：
- 底盘层 chassis_action_node.py 仍需要 watchdog 超时停车；
- 本文件负责“什么时候允许开始动”；
- 底盘文件负责“收到命令后如何执行”。
"""

import time
from enum import Enum

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String, Int32, Bool

IMAGE_W = 640
CENTER_X = IMAGE_W / 2.0


class State(Enum):
    IDLE = 0
    NAV_TO_TAG = 1
    ALIGN = 2
    WAIT_CONFIRM = 3
    DELIVERY_DONE = 4
    RETURN_HOME = 5
    SAFE_STOP = 6


class MainStateNode(Node):
    def __init__(self):
        super().__init__('main_state_node')

        # ===== 状态变量 =====
        self.state = State.IDLE
        self.target_id = None
        self.current_tag = None
        self.last_seen_time = None
        self.wait_start_time = None

        # 每一段任务的开始时间：只用于日志和后续扩展，不用于“没看见就 SAFE_STOP”
        self.nav_start_time = None
        self.return_start_time = None

        # 标记本段任务是否已经第一次看到目标
        self.has_seen_target_once = False
        self.has_seen_home_once = False

        # ===== 参数 =====
        # 因为你们现在 LEFT/RIGHT 使用 pivot 原地旋转，死区建议比普通弧形转向更大
        self.nav_deadband = 50
        self.align_deadband = 30

        # 运动过程中丢牌超过该时间，进入 SAFE_STOP
        self.lost_timeout = 6.0

        # WAIT_CONFIRM 等待确认时间
        self.wait_timeout = 20.0

        # 距离/尺度阈值：第一次联调建议放宽，跑通后再收紧
        self.align_span_thresh = 150
        self.done_span_thresh = 180

        # ===== 发布器 =====
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.cmd_pub = self.create_publisher(String, '/nav_cmd', 10)

        # ===== 订阅器 =====
        self.det_sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.det_callback,
            10
        )
        self.task_sub = self.create_subscription(
            Int32,
            '/task_target',
            self.task_callback,
            10
        )
        self.confirm_sub = self.create_subscription(
            Bool,
            '/confirm_btn',
            self.confirm_callback,
            10
        )

        # ===== 主循环：10 Hz =====
        self.timer = self.create_timer(0.1, self.loop)

        self.get_logger().info('MainStateNode started. STATE=IDLE')
        self.get_logger().info(
            f'params: nav_deadband={self.nav_deadband}px, '
            f'align_deadband={self.align_deadband}px, '
            f'lost_timeout={self.lost_timeout}s, '
            f'wait_timeout={self.wait_timeout}s, '
            f'align_span_thresh={self.align_span_thresh}, '
            f'done_span_thresh={self.done_span_thresh}'
        )

    # =========================
    # 回调区
    # =========================
    def task_callback(self, msg: Int32):
        """收到目标任务后，只进入等待识别状态，不直接启动车。"""
        self.target_id = int(msg.data)
        self.current_tag = None
        self.last_seen_time = None
        self.wait_start_time = None
        self.nav_start_time = time.time()
        self.return_start_time = None
        self.has_seen_target_once = False
        self.has_seen_home_once = False
        self.state = State.NAV_TO_TAG
        self.get_logger().info(
            f'Task received. target_id={self.target_id}, STATE=NAV_TO_TAG. '
            f'Waiting until target tag appears before motion.'
        )

    def confirm_callback(self, msg: Bool):
        if msg.data and self.state == State.WAIT_CONFIRM:
            self.state = State.DELIVERY_DONE
            self.get_logger().info('Confirm received. STATE=DELIVERY_DONE')

    def det_callback(self, msg: AprilTagDetectionArray):
        """只提取当前 target_id 对应的 tag。"""
        self.current_tag = None

        if self.target_id is None:
            return

        for d in msg.detections:
            if int(d.id) == int(self.target_id):
                cx = float(d.centre.x)
                cy = float(d.centre.y)
                ex = cx - CENTER_X
                xs = [p.x for p in d.corners]
                span_x = max(xs) - min(xs)

                self.current_tag = {
                    'id': int(d.id),
                    'cx': cx,
                    'cy': cy,
                    'ex': ex,
                    'span_x': float(span_x),
                    'margin': float(d.decision_margin),
                }
                self.last_seen_time = time.time()

                if self.state == State.NAV_TO_TAG:
                    self.has_seen_target_once = True
                elif self.state == State.RETURN_HOME:
                    self.has_seen_home_once = True
                break

    # =========================
    # 发布工具
    # =========================
    def publish_state(self):
        msg = String()
        msg.data = self.state.name
        self.state_pub.publish(msg)

    def publish_cmd(self, text: str):
        msg = String()
        msg.data = text
        self.cmd_pub.publish(msg)

    def tag_lost_too_long(self):
        """已经看见过目标后，才判断是否丢牌太久。"""
        if self.last_seen_time is None:
            return False
        return (time.time() - self.last_seen_time) > self.lost_timeout

    # =========================
    # 主循环
    # =========================
    def loop(self):
        self.publish_state()

        # 1. IDLE：明确停车
        if self.state == State.IDLE:
            self.publish_cmd('STOP')
            return

        # 2. NAV_TO_TAG：去任务目标牌
        if self.state == State.NAV_TO_TAG:
            # 关键修改：任务下发后，如果还没第一次看到目标牌，不发运动命令，也不发 STOP
            if self.current_tag is None and not self.has_seen_target_once:
                # 只等待目标出现在视野内，小车保持底盘当前静止状态
                return

            # 如果已经看到过目标，但运动中又丢了：必须 STOP，避免旧命令继续作用
            if self.current_tag is None and self.has_seen_target_once:
                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.get_logger().warn('Target tag lost too long in NAV_TO_TAG. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            # 接近目标后切换到精对准
            if span_x > self.align_span_thresh:
                self.publish_cmd('STOP')
                self.state = State.ALIGN
                self.get_logger().info('Target close enough. STATE=ALIGN')
                return

            if ex < -self.nav_deadband:
                self.publish_cmd('MICRO_LEFT')
            elif ex > self.nav_deadband:
                self.publish_cmd('MICRO_RIGHT')
            else:
                self.publish_cmd('MICRO_FORWARD')
            return

        # 3. ALIGN：目标站点精对准
        if self.state == State.ALIGN:
            if self.current_tag is None:
                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.get_logger().warn('Target tag lost too long in ALIGN. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            if abs(ex) <= self.align_deadband and span_x > self.done_span_thresh:
                self.publish_cmd('STOP')
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.get_logger().info('Arrived target. STATE=WAIT_CONFIRM')
                return

            if ex < -self.align_deadband:
                self.publish_cmd('MICRO_LEFT')
            elif ex > self.align_deadband:
                self.publish_cmd('MICRO_RIGHT')
            else:
                self.publish_cmd('MICRO_FORWARD')
            return

        # 4. WAIT_CONFIRM：等待确认
        if self.state == State.WAIT_CONFIRM:
            self.publish_cmd('STOP')
            if self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
            return

        # 5. DELIVERY_DONE：完成提示后切换为返航
        if self.state == State.DELIVERY_DONE:
            self.publish_cmd('STOP')

            if self.target_id != 0:
                self.target_id = 0
                self.current_tag = None
                self.last_seen_time = None
                self.return_start_time = time.time()
                self.has_seen_home_once = False
                self.state = State.RETURN_HOME
                self.get_logger().info('STATE=RETURN_HOME. Waiting until home tag appears before motion.')
            else:
                self.state = State.IDLE
                self.get_logger().info('STATE=IDLE')
            return

        # 6. RETURN_HOME：返回 ID 0 home 牌
        if self.state == State.RETURN_HOME:
            # 关键修改：返航开始后，如果还没第一次看到 home 牌，不发运动命令，也不发 STOP
            if self.current_tag is None and not self.has_seen_home_once:
                return

            # 如果返航过程中已经看到过 home，后来又丢了：停车保护
            if self.current_tag is None and self.has_seen_home_once:
                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.get_logger().warn('Home tag lost too long in RETURN_HOME. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            if abs(ex) <= self.align_deadband and span_x > self.done_span_thresh:
                self.publish_cmd('STOP')
                self.state = State.IDLE
                self.get_logger().info('Home reached. STATE=IDLE')
                return

            if ex < -self.align_deadband:
                self.publish_cmd('MICRO_LEFT')
            elif ex > self.align_deadband:
                self.publish_cmd('MICRO_RIGHT')
            else:
                self.publish_cmd('MICRO_FORWARD')
            return

        # 7. SAFE_STOP：明确停车
        if self.state == State.SAFE_STOP:
            self.publish_cmd('STOP')
            return


def main(args=None):
    rclpy.init(args=args)
    node = MainStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_cmd('STOP')
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
