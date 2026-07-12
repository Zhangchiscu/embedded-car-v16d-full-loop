#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
main_state.py

功能：
1. 订阅 /detections，读取 AprilTag 检测结果；
2. 订阅 /task_target，接收目标 AprilTag 编号；
3. 发布 /robot_state，输出状态机状态；
4. 发布 /nav_cmd，控制底盘执行 MICRO_LEFT / MICRO_RIGHT / FORWARD_STEP / STOP；
6. 新增 SEARCH_HOME：送达确认后先原地小幅搜索 ID0，检测到后再进入 RETURN_HOME；
5. 当前版本使用 span_x 作为临时距离指标：
   - 远距离：允许纠偏；
   - 中距离：少纠偏，多前进；
   - 近距离：禁止继续原地微转，直接停车/等待确认。

重要说明：
- 当前只使用双目相机左目；
- 左目相机相对车体中轴有偏移，所以正对中心不是固定 320；
- 采用动态中心：
      target_center_x = 320 + 0.23 * span_x
- span_x 越大，说明 AprilTag 越近；
- FORWARD_STEP 是“短时前进一步”，不是连续 FORWARD；
- 近距离阶段不再进行 MICRO_LEFT / MICRO_RIGHT，避免近距离过冲丢目标。
"""

import time
from enum import Enum
from statistics import median

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String, Int32, Bool


IMAGE_W = 640
IMAGE_CENTER_X = IMAGE_W / 2.0

# 左相机动态中心补偿系数：
# 实测：span_x≈165 时，正对 centre.x≈358
# k = (358 - 320) / 165 ≈ 0.23
LEFT_CAMERA_CENTER_K = 0.23


class State(Enum):
    IDLE = 0
    NAV_TO_TAG = 1
    WAIT_CONFIRM = 2
    DELIVERY_DONE = 3
    SEARCH_HOME = 4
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

        self.nav_start_time = None
        self.return_start_time = None

        self.has_seen_target_once = False
        self.has_seen_home_once = False

        self.target_seen_count = 0
        self.home_seen_count = 0

        # ===== SEARCH_HOME：确认送达后原地搜索 ID0 =====
        self.home_id = 0
        self.search_home_start_time = None
        self.last_search_cmd_time = 0.0
        self.search_home_timeout = 12.0
        self.search_cmd_interval = 0.8
        self.search_cmd = 'MICRO_LEFT'

        self.last_wait_log_time = 0.0

        # ===== 左相机动态中心标定 =====
        self.left_camera_center_k = LEFT_CAMERA_CENTER_K

        # ===== 短动作命令控制 =====
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.waiting_after_pulse = False

        # 短动作后等待车体稳定时间
        self.post_pulse_settle_time = 0.90

        # 短动作后收集多少帧新的 AprilTag 检测再判断
        self.post_pulse_need_frames = 4

        self.last_detection_time = None
        self.detection_seq = 0
        self.post_pulse_start_seq = 0
        self.post_pulse_frames = []

        # ===== 距离分段参数：暂时用 span_x 作为距离指标 =====
        # span_x 小：目标远；span_x 大：目标近。
        self.far_span_thresh = 100.0
        self.near_span_thresh = 160.0
        self.arrive_span_thresh = 170.0

        # ===== 不同距离阶段的横向容许窗口 =====
        self.far_turn_deadband = 80.0
        self.mid_turn_deadband = 120.0
        self.near_accept_deadband = 150.0
        self.near_large_error_deadband = 180.0

        # 连续看到多少帧才认为目标稳定出现
        self.min_seen_count = 2

        # 短动作命令基础限频
        self.pulse_cmd_interval = 0.30

        # 丢牌超时时间
        self.lost_timeout = 6.0

        # WAIT_CONFIRM 超时时间
        self.wait_timeout = 20.0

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
            f'params: image_center_x={IMAGE_CENTER_X:.1f}, '
            f'left_camera_center_k={self.left_camera_center_k:.3f}, '
            f'far_span_thresh={self.far_span_thresh}, '
            f'near_span_thresh={self.near_span_thresh}, '
            f'arrive_span_thresh={self.arrive_span_thresh}, '
            f'far_turn_deadband={self.far_turn_deadband}, '
            f'mid_turn_deadband={self.mid_turn_deadband}, '
            f'near_accept_deadband={self.near_accept_deadband}, '
            f'post_pulse_settle_time={self.post_pulse_settle_time}s, '
            f'post_pulse_need_frames={self.post_pulse_need_frames}, '
            f'lost_timeout={self.lost_timeout}s, '
            f'wait_timeout={self.wait_timeout}s, '
            f'search_home_timeout={self.search_home_timeout}s, '
            f'search_cmd_interval={self.search_cmd_interval}s, '
            f'search_cmd={self.search_cmd}'
        )

    # =========================
    # 工具函数
    # =========================

    def compute_dynamic_center_x(self, span_x: float) -> float:
        """
        根据 AprilTag 当前像素宽度动态计算左相机下的“车身正对中心”。

        span_x 小：距离远，中心接近 320；
        span_x 大：距离近，左相机偏置在图像中表现更明显，中心向右偏。
        """
        return IMAGE_CENTER_X + self.left_camera_center_k * float(span_x)

    def decide_nav_cmd_by_range(self, ex: float, span_x: float):
        """
        根据距离阶段和横向偏差决定底盘命令。

        返回：
        cmd: 'MICRO_LEFT' / 'MICRO_RIGHT' / 'FORWARD_STEP' / 'STOP'
        phase: 'FAR' / 'MID' / 'NEAR'
        arrived: 是否认为已经到达目标区域
        near_bad_alignment: 近距离但偏差过大，禁止继续原地微转
        """

        # ===== 远距离：允许纠偏 =====
        if span_x < self.far_span_thresh:
            phase = 'FAR'

            if ex < -self.far_turn_deadband:
                return 'MICRO_LEFT', phase, False, False

            if ex > self.far_turn_deadband:
                return 'MICRO_RIGHT', phase, False, False

            return 'FORWARD_STEP', phase, False, False

        # ===== 中距离：少转，多前进 =====
        if span_x < self.near_span_thresh:
            phase = 'MID'

            if ex < -self.mid_turn_deadband:
                return 'MICRO_LEFT', phase, False, False

            if ex > self.mid_turn_deadband:
                return 'MICRO_RIGHT', phase, False, False

            return 'FORWARD_STEP', phase, False, False

        # ===== 近距离：禁止继续原地微转 =====
        phase = 'NEAR'

        if span_x >= self.arrive_span_thresh and abs(ex) <= self.near_accept_deadband:
            return 'STOP', phase, True, False

        if abs(ex) > self.near_large_error_deadband:
            return 'STOP', phase, False, True

        return 'STOP', phase, False, False

    # =========================
    # 回调区
    # =========================

    def task_callback(self, msg: Int32):
        """收到目标任务后，进入导航状态，但不直接启动车，先等待稳定识别。"""
        self.target_id = int(msg.data)

        self.current_tag = None
        self.last_seen_time = None
        self.wait_start_time = None
        self.nav_start_time = time.time()
        self.return_start_time = None

        self.has_seen_target_once = False
        self.has_seen_home_once = False

        self.target_seen_count = 0
        self.home_seen_count = 0

        # ===== SEARCH_HOME：确认送达后原地搜索 ID0 =====
        self.home_id = 0
        self.search_home_start_time = None
        self.last_search_cmd_time = 0.0
        self.search_home_timeout = 12.0
        self.search_cmd_interval = 0.8
        self.search_cmd = 'MICRO_LEFT'

        self.last_wait_log_time = 0.0
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None

        self.waiting_after_pulse = False
        self.last_detection_time = None
        self.detection_seq = 0
        self.post_pulse_start_seq = 0
        self.post_pulse_frames = []

        self.state = State.NAV_TO_TAG

        self.publish_cmd('STOP')

        self.get_logger().info(
            f'Task received. target_id={self.target_id}, STATE=NAV_TO_TAG. '
            f'Waiting for stable target detection before motion.'
        )

    def confirm_callback(self, msg: Bool):
        if msg.data and self.state == State.WAIT_CONFIRM:
            self.state = State.DELIVERY_DONE
            self.reset_pulse_wait()
            self.publish_cmd('STOP')
            self.get_logger().info('Confirm received. STATE=DELIVERY_DONE')

    def det_callback(self, msg: AprilTagDetectionArray):
        """只提取当前 target_id 对应的 AprilTag。"""
        matched_tag = None

        if self.target_id is None:
            self.current_tag = None
            return

        for d in msg.detections:
            if int(d.id) == int(self.target_id):
                cx = float(d.centre.x)
                cy = float(d.centre.y)

                xs = [float(p.x) for p in d.corners]
                span_x = max(xs) - min(xs)

                dynamic_center_x = self.compute_dynamic_center_x(span_x)
                ex = cx - dynamic_center_x

                matched_tag = {
                    'id': int(d.id),
                    'cx': cx,
                    'cy': cy,
                    'ex': ex,
                    'span_x': float(span_x),
                    'target_center_x': float(dynamic_center_x),
                    'margin': float(d.decision_margin),
                }
                break

        self.current_tag = matched_tag

        if matched_tag is None:
            if self.state == State.NAV_TO_TAG and not self.has_seen_target_once:
                self.target_seen_count = 0
            elif self.state in [State.SEARCH_HOME, State.RETURN_HOME] and not self.has_seen_home_once:
                self.home_seen_count = 0
            return

        now = time.time()
        self.last_seen_time = now
        self.last_detection_time = now
        self.detection_seq += 1

        if self.waiting_after_pulse:
            if now - self.last_pulse_cmd_time >= self.post_pulse_settle_time:
                if self.detection_seq > self.post_pulse_start_seq:
                    self.post_pulse_frames.append(matched_tag.copy())

                    if len(self.post_pulse_frames) > 8:
                        self.post_pulse_frames = self.post_pulse_frames[-8:]

        if self.state == State.NAV_TO_TAG:
            self.target_seen_count += 1
            if self.target_seen_count >= self.min_seen_count:
                if not self.has_seen_target_once:
                    self.get_logger().info(
                        f'Target tag id={self.target_id} stable for '
                        f'{self.target_seen_count} frames. Motion enabled.'
                    )
                self.has_seen_target_once = True

        elif self.state in [State.SEARCH_HOME, State.RETURN_HOME]:
            self.home_seen_count += 1
            if self.home_seen_count >= self.min_seen_count:
                if not self.has_seen_home_once:
                    self.get_logger().info(
                        f'Home tag id=0 stable for '
                        f'{self.home_seen_count} frames. Return motion enabled.'
                    )
                self.has_seen_home_once = True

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

    def publish_pulse_cmd(self, text: str):
        """
        发布短动作命令：
        MICRO_LEFT / MICRO_RIGHT / FORWARD_STEP

        STOP 不是短动作，只停车，不进入 waiting_after_pulse。
        """
        now = time.time()

        if text == 'STOP':
            self.publish_cmd('STOP')
            self.last_pulse_cmd = 'STOP'
            return

        if self.waiting_after_pulse:
            return

        if now - self.last_pulse_cmd_time < self.pulse_cmd_interval:
            return

        self.publish_cmd(text)

        self.last_pulse_cmd_time = now
        self.last_pulse_cmd = text
        self.waiting_after_pulse = True
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

        # 发完动作后清空旧检测，避免下一轮拿旧 current_tag 决策
        self.current_tag = None

        self.get_logger().info(
            f'Publish pulse cmd: {text}. '
            f'Waiting settle={self.post_pulse_settle_time}s and '
            f'{self.post_pulse_need_frames} fresh frames.'
        )

    def wait_after_pulse_if_needed(self):
        """
        短动作后等待逻辑。
        返回 True：仍在等待，本轮 loop 不继续决策。
        返回 False：可以继续用稳定后的检测结果决策。
        """
        if not self.waiting_after_pulse:
            return False

        now = time.time()

        self.publish_cmd('STOP')

        if self.tag_lost_too_long():
            self.state = State.SAFE_STOP
            self.reset_pulse_wait()
            self.get_logger().warn('Tag lost after pulse motion. STATE=SAFE_STOP')
            return True

        if now - self.last_pulse_cmd_time < self.post_pulse_settle_time:
            return True

        if len(self.post_pulse_frames) < self.post_pulse_need_frames:
            return True

        ex_values = [f['ex'] for f in self.post_pulse_frames]
        span_values = [f['span_x'] for f in self.post_pulse_frames]
        cx_values = [f['cx'] for f in self.post_pulse_frames]
        cy_values = [f['cy'] for f in self.post_pulse_frames]
        center_values = [f['target_center_x'] for f in self.post_pulse_frames]
        margin_values = [f['margin'] for f in self.post_pulse_frames]

        stable_ex = float(median(ex_values))
        stable_span = float(median(span_values))
        stable_cx = float(median(cx_values))
        stable_cy = float(median(cy_values))
        stable_center_x = float(median(center_values))
        stable_margin = float(median(margin_values))

        self.current_tag = {
            'id': int(self.target_id),
            'cx': stable_cx,
            'cy': stable_cy,
            'ex': stable_ex,
            'span_x': stable_span,
            'target_center_x': stable_center_x,
            'margin': stable_margin,
        }

        self.waiting_after_pulse = False
        self.post_pulse_frames = []

        self.get_logger().info(
            f'Post-pulse stable detection: cx={stable_cx:.1f}, '
            f'target_center_x={stable_center_x:.1f}, '
            f'ex={stable_ex:.1f}px, span_x={stable_span:.1f}px, '
            f'k={self.left_camera_center_k:.3f}, '
            f'frames={self.post_pulse_need_frames}.'
        )

        return False

    def reset_pulse_wait(self):
        """状态切换时重置短动作等待状态。"""
        self.waiting_after_pulse = False
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.last_detection_time = None
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

    def log_waiting(self, text: str, interval: float = 2.0):
        now = time.time()
        if now - self.last_wait_log_time >= interval:
            self.get_logger().info(text)
            self.last_wait_log_time = now

    def tag_lost_too_long(self):
        if self.last_seen_time is None:
            return False
        return (time.time() - self.last_seen_time) > self.lost_timeout

    # =========================
    # 主循环
    # =========================

    def loop(self):
        self.publish_state()

        if self.state == State.IDLE:
            self.publish_cmd('STOP')
            return

        if self.state == State.NAV_TO_TAG:
            if self.wait_after_pulse_if_needed():
                return

            if self.current_tag is None and not self.has_seen_target_once:
                self.log_waiting(f'Waiting for target tag id={self.target_id}...')
                return

            if self.current_tag is None and self.has_seen_target_once:
                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.get_logger().warn('Target tag lost too long in NAV_TO_TAG. STATE=SAFE_STOP')
                return

            if not self.has_seen_target_once:
                self.log_waiting(
                    f'Target id={self.target_id} detected, stabilizing '
                    f'({self.target_seen_count}/{self.min_seen_count})...'
                )
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']
            cx = self.current_tag['cx']
            target_center_x = self.current_tag['target_center_x']

            cmd, phase, arrived, near_bad_alignment = self.decide_nav_cmd_by_range(ex, span_x)

            self.get_logger().info(
                f'DECISION phase={phase}, cmd={cmd}, '
                f'cx={cx:.1f}, target_center_x={target_center_x:.1f}, '
                f'ex={ex:.1f}px, span_x={span_x:.1f}px'
            )

            if arrived:
                self.publish_cmd('STOP')
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.reset_pulse_wait()
                self.get_logger().info(
                    f'Arrived target area. phase={phase}, ex={ex:.1f}px, '
                    f'span_x={span_x:.1f}. STATE=WAIT_CONFIRM'
                )
                return

            if near_bad_alignment:
                self.publish_cmd('STOP')
                self.log_waiting(
                    f'NEAR but large offset. Stop instead of turning. '
                    f'ex={ex:.1f}px, span_x={span_x:.1f}px'
                )
                return

            self.publish_pulse_cmd(cmd)
            return

        if self.state == State.WAIT_CONFIRM:
            self.publish_cmd('STOP')
            if self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
            return

        if self.state == State.DELIVERY_DONE:
            self.publish_cmd('STOP')

            # 送达确认后不直接 RETURN_HOME，而是先进入 SEARCH_HOME：
            # 原地/小幅转动搜索 ID0；检测稳定后再复用 RETURN_HOME 正常返航逻辑。
            if self.target_id != self.home_id:
                self.target_id = self.home_id
                self.current_tag = None
                self.last_seen_time = None
                self.return_start_time = None
                self.has_seen_home_once = False
                self.home_seen_count = 0
                self.last_wait_log_time = 0.0
                self.search_home_start_time = time.time()
                self.last_search_cmd_time = 0.0
                self.reset_pulse_wait()
                self.state = State.SEARCH_HOME
                self.get_logger().info(
                    'STATE=SEARCH_HOME. Switch target_id=0 and start scanning for home tag.'
                )
            else:
                self.state = State.IDLE
                self.reset_pulse_wait()
                self.get_logger().info('STATE=IDLE')
            return

        if self.state == State.SEARCH_HOME:
            # 搜索阶段只负责把 ID0 找进视野；找到后再进入 RETURN_HOME 做正常导航。
            now = time.time()

            if self.has_seen_home_once:
                self.publish_cmd('STOP')
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.state = State.RETURN_HOME
                self.get_logger().info(
                    'Home tag id=0 detected stably in SEARCH_HOME. '
                    'STATE=RETURN_HOME. Start normal return navigation.'
                )
                return

            if self.search_home_start_time is not None:
                if now - self.search_home_start_time > self.search_home_timeout:
                    self.publish_cmd('STOP')
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.get_logger().warn(
                        'SEARCH_HOME timeout. Cannot find home tag id=0. STATE=SAFE_STOP'
                    )
                    return

            if now - self.last_search_cmd_time >= self.search_cmd_interval:
                self.publish_cmd(self.search_cmd)
                self.last_search_cmd_time = now
                self.get_logger().info(
                    f'[SEARCH_HOME] cmd={self.search_cmd}. Scanning for home tag id=0...'
                )
            else:
                self.publish_cmd('STOP')

            return

        if self.state == State.RETURN_HOME:
            if self.wait_after_pulse_if_needed():
                return

            if self.current_tag is None and not self.has_seen_home_once:
                self.log_waiting('Waiting for home tag id=0...')
                return

            if self.current_tag is None and self.has_seen_home_once:
                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.get_logger().warn('Home tag lost too long in RETURN_HOME. STATE=SAFE_STOP')
                return

            if not self.has_seen_home_once:
                self.log_waiting(
                    f'Home tag detected, stabilizing '
                    f'({self.home_seen_count}/{self.min_seen_count})...'
                )
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']
            cx = self.current_tag['cx']
            target_center_x = self.current_tag['target_center_x']

            cmd, phase, arrived, near_bad_alignment = self.decide_nav_cmd_by_range(ex, span_x)

            self.get_logger().info(
                f'RETURN DECISION phase={phase}, cmd={cmd}, '
                f'cx={cx:.1f}, target_center_x={target_center_x:.1f}, '
                f'ex={ex:.1f}px, span_x={span_x:.1f}px'
            )

            if arrived:
                self.publish_cmd('STOP')
                self.state = State.IDLE
                self.reset_pulse_wait()
                self.get_logger().info(
                    f'Home reached. phase={phase}, ex={ex:.1f}px, '
                    f'span_x={span_x:.1f}. STATE=IDLE'
                )
                return

            if near_bad_alignment:
                self.publish_cmd('STOP')
                self.log_waiting(
                    f'NEAR home but large offset. Stop instead of turning. '
                    f'ex={ex:.1f}px, span_x={span_x:.1f}px'
                )
                return

            self.publish_pulse_cmd(cmd)
            return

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