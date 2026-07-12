#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
main_state_SH.py

整合版状态机：
1. 保留 SEARCH_HOME / RETURN_HOME 搜索返航流程；
2. 恢复并使用相机标定后的动态中心：
      target_center_x = 314.5 + 0.373 * span_x
3. 恢复并使用新版距离阶段：
      OUT_OF_RANGE / APPROACH / BUFFER / FINAL_ALIGN / TOO_CLOSE
4. 保留短动作后等待稳定并收集新检测帧的逻辑；
5. FINAL_ALIGN 阶段不再 FORWARD_STEP，只允许有限次 MICRO_LEFT / MICRO_RIGHT。

命令流：
    IDLE
    -> NAV_TO_TAG
    -> WAIT_CONFIRM
    -> DELIVERY_DONE
    -> SEARCH_HOME
    -> RETURN_HOME
    -> IDLE / SAFE_STOP
"""

import time
from enum import Enum
from statistics import median

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String, Int32, Bool


# =========================
# 相机与动态中心标定
# =========================

IMAGE_W = 640
IMAGE_CENTER_X = IMAGE_W / 2.0

# 根据相机距离标定结果：
# target_center_x = CENTER_B + CENTER_K * span_x
# 不再使用旧公式 320 + 0.23 * span_x
CENTER_B = 314.5
CENTER_K = 0.373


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

        self.last_wait_log_time = 0.0

        # ===== Home / Search =====
        self.home_id = 0
        self.search_home_start_time = None
        self.last_search_cmd_time = 0.0
        self.search_home_timeout = 35.0
        self.search_cmd_interval = 0.8
        self.search_cmd = 'SEARCH_LEFT'

        # ===== 动态中心标定参数 =====
        self.center_b = CENTER_B
        self.center_k = CENTER_K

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

        # =========================
        # 新版距离阶段参数
        # =========================
        #
        # 标定结果大致对应：
        # span_x ≈ 48  -> 约 100 cm，最远识别边界
        # span_x ≈ 90  -> 约 50 cm，进入 BUFFER
        # span_x ≈ 160 -> 约 25 cm，进入 FINAL_ALIGN
        # span_x ≈ 182 -> 约 21~22 cm，TOO_CLOSE
        self.min_work_span_thresh = 48.0
        self.buffer_span_thresh = 90.0
        self.final_span_thresh = 160.0
        self.hard_stop_span_thresh = 182.0

        # 横向误差死区：当前稳定测试版
        self.approach_deadband = 60.0
        self.buffer_deadband = 85.0
        self.final_deadband = 100.0

        # FINAL_ALIGN 阶段保护
        self.final_large_error_deadband = 220.0
        self.max_final_adjust_count = 3
        self.final_adjust_count = 0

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
            f'params: center_b={self.center_b:.3f}, center_k={self.center_k:.3f}, '
            f'min_work_span_thresh={self.min_work_span_thresh}, '
            f'buffer_span_thresh={self.buffer_span_thresh}, '
            f'final_span_thresh={self.final_span_thresh}, '
            f'hard_stop_span_thresh={self.hard_stop_span_thresh}, '
            f'approach_deadband={self.approach_deadband}, '
            f'buffer_deadband={self.buffer_deadband}, '
            f'final_deadband={self.final_deadband}, '
            f'final_large_error_deadband={self.final_large_error_deadband}, '
            f'max_final_adjust_count={self.max_final_adjust_count}, '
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
        """根据 span_x 计算左相机下车身正对中心。"""
        return self.center_b + self.center_k * float(span_x)

    def decide_nav_cmd_by_range(self, ex: float, span_x: float):
        """
        根据距离阶段和横向偏差决定底盘命令。

        返回：
            cmd: 'MICRO_LEFT' / 'MICRO_RIGHT' / 'FORWARD_STEP' / 'STOP'
            phase: OUT_OF_RANGE / APPROACH / BUFFER / FINAL_ALIGN / TOO_CLOSE
            arrived: 是否认为已到达
            near_bad_alignment: 近距离状态下不适合继续强行运动
        """

        # ===== 0. 太远：处于识别边界，不启动车 =====
        if span_x < self.min_work_span_thresh:
            return 'STOP', 'OUT_OF_RANGE', False, False

        # ===== 1. 过近保护 =====
        if span_x >= self.hard_stop_span_thresh:
            phase = 'TOO_CLOSE'

            if abs(ex) <= self.final_deadband:
                return 'STOP', phase, True, False

            return 'STOP', phase, False, True

        # ===== 2. 最终对准区：不允许 FORWARD_STEP =====
        if span_x >= self.final_span_thresh:
            phase = 'FINAL_ALIGN'

            if abs(ex) <= self.final_deadband:
                return 'STOP', phase, True, False

            if abs(ex) > self.final_large_error_deadband:
                return 'STOP', phase, False, True

            if self.final_adjust_count >= self.max_final_adjust_count:
                return 'STOP', phase, False, True

            if ex < -self.final_deadband:
                return 'MICRO_LEFT', phase, False, False

            if ex > self.final_deadband:
                return 'MICRO_RIGHT', phase, False, False

            return 'STOP', phase, True, False

        # ===== 3. BUFFER：到达前缓冲区 =====
        if span_x >= self.buffer_span_thresh:
            phase = 'BUFFER'

            if ex < -self.buffer_deadband:
                return 'MICRO_LEFT', phase, False, False

            if ex > self.buffer_deadband:
                return 'MICRO_RIGHT', phase, False, False

            return 'FORWARD_STEP', phase, False, False

        # ===== 4. APPROACH：正常接近区 =====
        phase = 'APPROACH'

        if ex < -self.approach_deadband:
            return 'MICRO_LEFT', phase, False, False

        if ex > self.approach_deadband:
            return 'MICRO_RIGHT', phase, False, False

        return 'FORWARD_STEP', phase, False, False

    def update_final_adjust_counter(self, phase: str, cmd: str, published: bool):
        """FINAL_ALIGN 阶段近距离微调计数，防止无限左右修。"""
        if not published:
            return

        if phase != 'FINAL_ALIGN':
            self.final_adjust_count = 0
            return

        if cmd in ['MICRO_LEFT', 'MICRO_RIGHT']:
            self.final_adjust_count += 1

    def reset_search_home(self):
        self.search_home_start_time = None
        self.last_search_cmd_time = 0.0

    def reset_pulse_wait(self):
        """状态切换时重置短动作等待状态。"""
        self.waiting_after_pulse = False
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.last_detection_time = None
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

    def reset_common_nav_memory(self):
        self.current_tag = None
        self.last_seen_time = None
        self.last_wait_log_time = 0.0
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.waiting_after_pulse = False
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []
        self.final_adjust_count = 0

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
    # 回调区
    # =========================

    def task_callback(self, msg: Int32):
        """收到目标任务后，进入导航状态，但不直接启动车，先等待稳定识别。"""
        self.target_id = int(msg.data)

        self.reset_common_nav_memory()
        self.reset_search_home()

        self.wait_start_time = None
        self.nav_start_time = time.time()
        self.return_start_time = None

        self.has_seen_target_once = False
        self.has_seen_home_once = False
        self.target_seen_count = 0
        self.home_seen_count = 0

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
            self.final_adjust_count = 0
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
                        f'Home tag id={self.home_id} stable for '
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
        发布短动作命令。

        返回：
            True  = 确实发布了命令；
            False = 因为等待/限频，没有发布。
        """
        now = time.time()

        if text == 'STOP':
            self.publish_cmd('STOP')
            self.last_pulse_cmd = 'STOP'
            return True

        if self.waiting_after_pulse:
            return False

        if now - self.last_pulse_cmd_time < self.pulse_cmd_interval:
            return False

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

        return True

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
            self.final_adjust_count = 0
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
            f'center_b={self.center_b:.3f}, center_k={self.center_k:.3f}, '
            f'final_adjust_count={self.final_adjust_count}/{self.max_final_adjust_count}, '
            f'frames={self.post_pulse_need_frames}.'
        )

        return False

    # =========================
    # 导航处理
    # =========================

    def handle_nav_logic(self, is_return: bool = False):
        """
        NAV_TO_TAG 和 RETURN_HOME 共用的导航逻辑。

        is_return=False:
            到达后进入 WAIT_CONFIRM

        is_return=True:
            到达后进入 IDLE
        """
        prefix = 'RETURN ' if is_return else ''

        if self.wait_after_pulse_if_needed():
            return

        if self.current_tag is None:
            if is_return:
                if not self.has_seen_home_once:
                    self.log_waiting('Waiting for home tag id=0...')
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.final_adjust_count = 0
                    self.get_logger().warn('Home tag lost too long in RETURN_HOME. STATE=SAFE_STOP')
                return

            else:
                if not self.has_seen_target_once:
                    self.log_waiting(f'Waiting for target tag id={self.target_id}...')
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.final_adjust_count = 0
                    self.get_logger().warn('Target tag lost too long in NAV_TO_TAG. STATE=SAFE_STOP')
                return

        if is_return:
            if not self.has_seen_home_once:
                self.log_waiting(
                    f'Home tag detected, stabilizing '
                    f'({self.home_seen_count}/{self.min_seen_count})...'
                )
                return
        else:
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
            f'{prefix}DECISION phase={phase}, cmd={cmd}, '
            f'cx={cx:.1f}, target_center_x={target_center_x:.1f}, '
            f'ex={ex:.1f}px, span_x={span_x:.1f}px, '
            f'final_adjust_count={self.final_adjust_count}/{self.max_final_adjust_count}'
        )

        if arrived:
            self.publish_cmd('STOP')
            self.reset_pulse_wait()
            self.final_adjust_count = 0

            if is_return:
                self.state = State.IDLE
                self.get_logger().info(
                    f'Home reached. phase={phase}, ex={ex:.1f}px, '
                    f'span_x={span_x:.1f}. STATE=IDLE'
                )
            else:
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.get_logger().info(
                    f'Arrived target area. phase={phase}, ex={ex:.1f}px, '
                    f'span_x={span_x:.1f}. STATE=WAIT_CONFIRM'
                )
            return

        if near_bad_alignment:
            self.publish_cmd('STOP')
            self.log_waiting(
                f'{phase}: bad alignment or adjust limit reached. '
                f'Stop instead of forcing motion. '
                f'ex={ex:.1f}px, span_x={span_x:.1f}px, '
                f'final_adjust_count={self.final_adjust_count}/{self.max_final_adjust_count}'
            )
            return

        published = self.publish_pulse_cmd(cmd)
        self.update_final_adjust_counter(phase, cmd, published)

    # =========================
    # 主循环
    # =========================

    def loop(self):
        self.publish_state()

        if self.state == State.IDLE:
            self.publish_cmd('STOP')
            return

        if self.state == State.NAV_TO_TAG:
            self.handle_nav_logic(is_return=False)
            return

        if self.state == State.WAIT_CONFIRM:
            self.publish_cmd('STOP')
            if self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.final_adjust_count = 0
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
            return

        if self.state == State.DELIVERY_DONE:
            self.publish_cmd('STOP')

            # 送达确认后不直接 RETURN_HOME，而是先 SEARCH_HOME：
            # 原地/小幅转动搜索 ID0；检测稳定后再复用 RETURN_HOME 正常导航逻辑。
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
                self.final_adjust_count = 0
                self.state = State.SEARCH_HOME
                self.get_logger().info(
                    'STATE=SEARCH_HOME. Switch target_id=0 and start scanning for home tag.'
                )
            else:
                self.state = State.IDLE
                self.reset_pulse_wait()
                self.final_adjust_count = 0
                self.get_logger().info('STATE=IDLE')
            return

        if self.state == State.SEARCH_HOME:
            now = time.time()

            # 找到 ID0 并稳定识别后，进入正常 RETURN_HOME 导航
            if self.has_seen_home_once:
                self.publish_cmd('STOP')
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.final_adjust_count = 0
                self.state = State.RETURN_HOME
                self.get_logger().info(
                    'Home tag id=0 detected stably in SEARCH_HOME. '
                    'STATE=RETURN_HOME. Start normal return navigation.'
                )
                return

            # 搜索超时
            if self.search_home_start_time is not None:
                if now - self.search_home_start_time > self.search_home_timeout:
                    self.publish_cmd('STOP')
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.final_adjust_count = 0
                    self.get_logger().warn(
                        f'SEARCH_HOME timeout (>{self.search_home_timeout:.1f}s). '
                        'Cannot find home tag id=0. STATE=SAFE_STOP'
                    )
                    return

            # 周期性发布搜索命令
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
            self.handle_nav_logic(is_return=True)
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
