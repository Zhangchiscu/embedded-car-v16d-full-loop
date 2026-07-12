#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
main_state_target3d.py

【总体功能】

这是基于 main_state_SH.py 流程重构的新状态机版本。

核心变化：

    旧版：
        /detections → centre.x / span_x → 像素偏差与像素宽度控制

    新版：
        /target_3d → x / z / valid / distance_stage_by_z → 真实三维 X/Z 控制

本状态机保留 main_state_SH.py 的完整业务流程：

    IDLE
    → NAV_TO_TAG
    → WAIT_CONFIRM
    → DELIVERY_DONE
    → SEARCH_HOME
    → RETURN_HOME
    → IDLE / SAFE_STOP

并新增：

    BACK_TO_FINAL_ALIGN

用于处理：

    Z 已进入 ARRIVED 区，但 |X| 仍然过大；
    此时不允许抓取，也不在近距离硬修正；
    先直线微后退到 Z≈0.47 m，再重新进入 FINAL_ALIGN。

【ID 切换逻辑】

    目标点：ID2；
    起点/home：ID0。

本状态机通过 /target_3d_target_id 通知 target_3d_monitor.py 当前应该跟踪哪个 ID。

    收到 /task_target=2：
        发布 /target_3d_target_id=2；
        使用 /target_3d 导航到目标点。

    目标点确认完成后：
        发布 /target_3d_target_id=0；
        进入 SEARCH_HOME；
        找到 ID0 后进入 RETURN_HOME；
        使用 /target_3d 导航回 home。

【重要前提】

1. target_3d_monitor.py 必须是支持动态 ID 的版本；
2. 底盘执行层必须支持以下 /nav_cmd：
       STOP
       FORWARD_STEP
       MICRO_FORWARD
       MICRO_LEFT
       MICRO_RIGHT
       MICRO_BACKWARD
       SEARCH_LEFT
3. 如果底盘还没有 MICRO_BACKWARD，应先在 chassis_action_node.py / micro_motion_module.py 中补齐。
"""

import json
import math
import time
from enum import Enum
from statistics import median

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Int32, Bool
from apriltag_msgs.msg import AprilTagDetectionArray
from sensor_msgs.msg import Imu


class State(Enum):
    IDLE = 0
    NAV_TO_TAG = 1
    WAIT_CONFIRM = 2
    DELIVERY_DONE = 3
    SEARCH_HOME = 4
    RETURN_HOME = 5
    BACK_TO_FINAL_ALIGN = 6
    SAFE_STOP = 7
    AVOID_FIXED_BYPASS = 8
    AVOID_REACQUIRE_TARGET = 9


class MainStateNode(Node):
    def __init__(self):
        super().__init__('main_state_node')

        # =========================
        # 状态变量
        # =========================
        self.state = State.IDLE

        # 当前希望导航的 AprilTag ID：
        #   任务目标通常为 2；
        #   home 起点为 0。
        self.target_id = None
        self.home_id = 0

        # 当前 /target_3d 最新稳定数据。
        self.current_target3d = None
        self.last_seen_time = None
        self.wait_start_time = None
        self.nav_start_time = None
        self.return_start_time = None

        self.has_seen_target_once = False
        self.has_seen_home_once = False
        self.target_seen_count = 0
        self.home_seen_count = 0
        self.min_seen_count = 2

        # Step21D：二维 AprilTag 获取状态。
        # /target_3d 即使 valid=false，只要 id 对，也说明二维检测看到了 tag。
        self.target2d_seen_time = None
        self.target2d_seen_count = 0
        self.target2d_timeout = 0.80
        self.target_acquire_last_search_cmd_time = 0.0
        self.target_acquire_search_cmd_interval = 0.80
        self.target_acquire_search_cmd = 'SEARCH_LEFT'

        # =========================
        # FAR 2D GUIDANCE 参数
        # 远距离/深度无效时，只要 /detections 能看到当前 AprilTag ID，
        # 就用二维像素偏差粗导航；进入有效深度区后自动切回 /target_3d 三维导航。
        # =========================
        self.far_2d_center_x_px = 640.0
        self.far_2d_deadband_px = 260.0
        self.far_2d_cmd_interval = 0.80
        self.detection2d_timeout = 1.20
        self.current_detection2d = None
        self.last_detection2d_time = None
        self.last_far_2d_cmd_time = 0.0

        self.last_wait_log_time = 0.0

        # =========================
        # /target_3d 新鲜度
        # =========================
        self.target3d_timeout = 0.8

        # =========================
        # SEARCH_HOME 参数
        # =========================
        self.search_home_start_time = None
        self.search_home_timeout = 35.0
        self.last_search_cmd_time = 0.0
        self.search_cmd_interval = 0.8
        self.search_cmd = 'SEARCH_LEFT'

        # =========================
        # 短动作命令控制
        # =========================
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.waiting_after_pulse = False

        self.post_pulse_settle_time = 0.90
        self.post_pulse_need_frames = 4

        self.last_detection_time = None
        self.detection_seq = 0
        self.post_pulse_start_seq = 0
        self.post_pulse_frames = []

        self.pulse_cmd_interval = 0.30

        # =========================
        # 超时参数
        # =========================
        self.lost_timeout = 6.0
        self.wait_timeout = 20.0

        # =========================
        # X/Z 控制阈值
        # 来自 Gemini 336 横向视野边界标定和最终停车分析
        # =========================
        self.arrived_x_limit = 0.05
        self.final_align_x_limit = 0.12
        self.final_align_hard_x_limit = 0.20
        self.buffer_x_limit = 0.25
        self.approach_x_limit = 0.60
        self.search_x_limit = 1.00

        self.back_target_z_m = 0.47
        self.back_recover_max_steps = 3
        self.back_recover_steps = 0
        self.back_return_mode = False

        # 到达验收：必须连续多帧满足 Z/X。
        self.arrived_confirm_frames = 3
        self.arrived_ok_count = 0

        # 周期性重发当前希望 target_3d_monitor 跟踪的 ID，避免节点重启后 ID 不同步。
        self.last_target_id_pub_time = 0.0
        self.target_id_pub_interval = 1.0

        # =========================
        # Step21：固定宏动作避障参数
        # =========================
        self.enable_fixed_bypass = True
        self.obstacle_state_timeout = 0.80
        self.obstacle_free_side_confirm_frames = 3
        self.bypass_trigger_levels = ['STOP', 'WARN']

        # 接近 AprilTag 对接区时，不触发固定绕障，避免把目标板/对接区误当障碍绕开。
        self.bypass_ignore_target_z_below_m = 0.75

        # LEFT：已通过 split-turn 实车验证。
        self.left_first_target_deg = 60.0
        self.left_second_target_deg = 54.0
        self.left_lateral_steps = 2
        self.left_pass_steps = 5
        self.left_forward_step_wait = 1.05

        # RIGHT：已通过原固定宏动作实车验证。
        self.right_first_target_deg = 60.0
        self.right_second_target_deg = 60.0
        self.right_lateral_steps = 2
        self.right_pass_steps = 5
        self.right_forward_step_wait = 1.50

        self.bypass_pre_stop_time = 0.60
        self.bypass_stop_settle_time = 0.18
        self.bypass_final_stop_time = 0.50
        self.bypass_turn_cmd_interval = 0.12
        self.bypass_max_turn_sec = 6.0
        self.bypass_reacquire_timeout = 35.0
        self.bypass_reacquire_cmd_interval = 0.85

        self.gyro_axis = 'y'
        self.current_obstacle_state = None
        self.last_obstacle_time = None
        self.obstacle_free_side_candidate = 'UNKNOWN'
        self.obstacle_free_side_stable_count = 0

        self.latest_gyro_w = None
        self.avoid_gyro_bias = 0.0
        self.avoid_bias_samples = []
        self.avoid_integrating = False
        self.avoid_angle_rad = 0.0
        self.avoid_last_imu_time = None

        self.avoid_side = None
        self.avoid_stage = None
        self.avoid_stage_start_time = None
        self.avoid_turn_direction = None
        self.avoid_turn_target_deg = 0.0
        self.avoid_last_turn_cmd_time = 0.0
        self.avoid_forward_total_steps = 0
        self.avoid_forward_done_steps = 0
        self.avoid_forward_wait = 1.0
        self.avoid_forward_phase = 'IDLE'
        self.avoid_forward_phase_start_time = 0.0
        self.avoid_reacquire_start_time = None
        self.avoid_last_reacquire_cmd_time = 0.0

        # =========================
        # 发布器
        # =========================
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.cmd_pub = self.create_publisher(String, '/nav_cmd', 10)

        # 通知 target_3d_monitor 当前应跟踪哪个 ID。
        self.target3d_target_pub = self.create_publisher(Int32, '/target_3d_target_id', 10)

        # =========================
        # 订阅器
        # =========================
        self.target3d_sub = self.create_subscription(
            String,
            '/target_3d',
            self.target3d_callback,
            10
        )

        self.detections2d_sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.detections2d_callback,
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

        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle_state',
            self.obstacle_callback,
            10
        )

        self.imu_sub = self.create_subscription(
            Imu,
            '/camera/gyro_accel/sample',
            self.imu_callback,
            50
        )

        # 主循环：10 Hz
        self.timer = self.create_timer(0.1, self.loop)

        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')
        self.get_logger().warn('STEP21G ACTIVE: segmented X/Z 3D guidance + FAR_2D fallback restored.')
        self.get_logger().info(
            f'params: target3d_timeout={self.target3d_timeout}s, '
            f'arrived_x_limit={self.arrived_x_limit:.2f}m, '
            f'final_align_x_limit={self.final_align_x_limit:.2f}m, '
            f'buffer_x_limit={self.buffer_x_limit:.2f}m, '
            f'approach_x_limit={self.approach_x_limit:.2f}m, '
            f'search_x_limit={self.search_x_limit:.2f}m, '
            f'back_target_z={self.back_target_z_m:.2f}m, '
            f'back_recover_max_steps={self.back_recover_max_steps}, '
            f'arrived_confirm_frames={self.arrived_confirm_frames}, '
            f'fixed_bypass_enable={self.enable_fixed_bypass}, '
            f'LEFT=({self.left_first_target_deg:.1f}/{self.left_second_target_deg:.1f}, '
            f'lat={self.left_lateral_steps}, pass={self.left_pass_steps}, wait={self.left_forward_step_wait:.2f}), '
            f'RIGHT=({self.right_first_target_deg:.1f}/{self.right_second_target_deg:.1f}, '
            f'lat={self.right_lateral_steps}, pass={self.right_pass_steps}, wait={self.right_forward_step_wait:.2f})'
        )

    # =========================
    # 工具函数
    # =========================

    def publish_state(self):
        msg = String()
        msg.data = self.state.name
        self.state_pub.publish(msg)

    def publish_cmd(self, text: str):
        msg = String()
        msg.data = text
        self.cmd_pub.publish(msg)

    def publish_target3d_target_id(self, force: bool = False):
        """
        通知 target_3d_monitor.py 当前应该跟踪哪个 AprilTag ID。
        """
        if self.target_id is None:
            return

        now = time.time()
        if not force and now - self.last_target_id_pub_time < self.target_id_pub_interval:
            return

        msg = Int32()
        msg.data = int(self.target_id)
        self.target3d_target_pub.publish(msg)
        self.last_target_id_pub_time = now

        if force:
            self.get_logger().info(f'Publish /target_3d_target_id={self.target_id}')

    def log_waiting(self, text: str, interval: float = 2.0):
        now = time.time()
        if now - self.last_wait_log_time >= interval:
            self.get_logger().info(text)
            self.last_wait_log_time = now

    def target3d_fresh(self):
        if self.current_target3d is None:
            return False
        if self.last_seen_time is None:
            return False
        return (time.time() - self.last_seen_time) <= self.target3d_timeout

    def target2d_fresh(self):
        if getattr(self, 'target2d_seen_time', None) is None:
            return False
        return (time.time() - self.target2d_seen_time) <= self.target2d_timeout

    def tag_lost_too_long(self):
        if self.last_seen_time is None:
            return False
        return (time.time() - self.last_seen_time) > self.lost_timeout

    def reset_search_home(self):
        self.search_home_start_time = None
        self.last_search_cmd_time = 0.0

    def reset_pulse_wait(self):
        self.waiting_after_pulse = False
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.last_detection_time = None
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

    def reset_common_nav_memory(self):
        self.current_target3d = None
        self.last_seen_time = None
        self.last_wait_log_time = 0.0

        self.last_pulse_cmd_time = 0.0
        self.target2d_seen_time = None
        self.target2d_seen_count = 0
        self.target_acquire_last_search_cmd_time = 0.0
        self.current_detection2d = None
        self.last_detection2d_time = None
        self.last_far_2d_cmd_time = 0.0

        self.last_pulse_cmd = None
        self.waiting_after_pulse = False
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

        self.arrived_ok_count = 0
        self.back_recover_steps = 0
        self.back_return_mode = False

        self.avoid_side = None
        self.avoid_stage = None
        self.avoid_integrating = False
        self.avoid_bias_samples = []
        self.avoid_reacquire_start_time = None
        self.obstacle_free_side_candidate = 'UNKNOWN'
        self.obstacle_free_side_stable_count = 0

    # =========================
    # 回调区
    # =========================

    def task_callback(self, msg: Int32):
        """
        收到目标任务后，切换 target_3d_monitor 跟踪 ID，并进入 NAV_TO_TAG。
        """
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
        self.publish_target3d_target_id(force=True)

        self.get_logger().info(
            f'Task received. target_id={self.target_id}, STATE=NAV_TO_TAG. '
            f'Waiting for stable /target_3d before motion.'
        )

    def confirm_callback(self, msg: Bool):
        if msg.data and self.state == State.WAIT_CONFIRM:
            self.state = State.DELIVERY_DONE
            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.publish_cmd('STOP')
            self.get_logger().info('Confirm received. STATE=DELIVERY_DONE')

    def _detection_id_to_int(self, det):
        """
        兼容 apriltag_msgs 中 id 可能是 int/list/array 的情况。
        """
        raw = getattr(det, 'id', None)
        if raw is None:
            return None
        try:
            if hasattr(raw, '__len__') and not isinstance(raw, (str, bytes)):
                if len(raw) == 0:
                    return None
                raw = raw[0]
            return int(raw)
        except Exception:
            return None

    def _detection_center_uv(self, det):
        """
        兼容 det.centre / det.center / det.corners 三种字段。
        """
        try:
            if hasattr(det, 'centre'):
                return float(det.centre.x), float(det.centre.y)
            if hasattr(det, 'center'):
                return float(det.center.x), float(det.center.y)
            if hasattr(det, 'corners') and len(det.corners) > 0:
                xs = [float(p.x) for p in det.corners]
                ys = [float(p.y) for p in det.corners]
                return sum(xs) / len(xs), sum(ys) / len(ys)
        except Exception:
            return None
        return None

    def detections2d_callback(self, msg: AprilTagDetectionArray):
        """
        订阅原始二维 AprilTag 检测。
        注意：这里不要求深度有效。只要当前 target_id 的二维 Tag 在画面里，
        就记录 u/v，供远距离二维导航使用。
        """
        if self.target_id is None:
            return

        best = None
        best_margin = -1.0

        for det in msg.detections:
            det_id = self._detection_id_to_int(det)
            if det_id is None or int(det_id) != int(self.target_id):
                continue

            uv = self._detection_center_uv(det)
            if uv is None:
                continue

            try:
                margin = float(getattr(det, 'decision_margin', 0.0))
            except Exception:
                margin = 0.0

            if best is None or margin > best_margin:
                best = (det_id, uv[0], uv[1], margin)
                best_margin = margin

        if best is None:
            return

        det_id, u, v, margin = best
        self.current_detection2d = {
            'id': int(det_id),
            'u': float(u),
            'v': float(v),
            'decision_margin': float(margin),
        }
        self.last_detection2d_time = time.time()
        # 同步更新旧的 target2d_fresh 标记，避免 NAV_TO_TAG 误判为完全没看到 tag。
        self.target2d_seen_time = self.last_detection2d_time
        self.target2d_seen_count += 1

    def detection2d_fresh(self):
        if self.current_detection2d is None:
            return False
        if self.last_detection2d_time is None:
            return False
        if self.target_id is None:
            return False
        if int(self.current_detection2d.get('id', -999999)) != int(self.target_id):
            return False
        return (time.time() - self.last_detection2d_time) <= self.detection2d_timeout

    def decide_far_2d_cmd(self):
        d = self.current_detection2d or {}
        u = float(d.get('u', self.far_2d_center_x_px))
        err_px = u - self.far_2d_center_x_px

        if abs(err_px) <= self.far_2d_deadband_px:
            return 'FORWARD_STEP', err_px, 'FAR_2D_FORWARD_WIDE_CENTER'

        if err_px > 0:
            return 'MICRO_RIGHT', err_px, 'FAR_2D_CORRECT_RIGHT'
        return 'MICRO_LEFT', err_px, 'FAR_2D_CORRECT_LEFT'

    def handle_far_2d_guidance(self, return_state: State, allow_with_target3d: bool = False):
        """
        远距离二维粗导航：
        - /target_3d 不新鲜、深度无效或超范围时启用；
        - /detections 看到当前 ID 后，根据 u 与图像中心的偏差发粗动作；
        - 一旦 /target_3d 有效，外层逻辑自动切回三维 X/Z 导航。
        """
        if (not allow_with_target3d) and self.target3d_fresh():
            return False

        if not self.detection2d_fresh():
            return False

        now = time.time()
        cmd, err_px, phase = self.decide_far_2d_cmd()

        if now - self.last_far_2d_cmd_time >= self.far_2d_cmd_interval:
            self.publish_cmd(cmd)
            self.last_far_2d_cmd_time = now
            self.get_logger().info(
                f'{phase}: cmd={cmd}, id={self.target_id}, '
                f'u_error={err_px:.1f}px, deadband={self.far_2d_deadband_px:.1f}px. '
                f'2D guidance active; waiting usable /target_3d, then return to {return_state.name}.'
            )
        else:
            self.publish_cmd('STOP')

        return True

    def target3d_callback(self, msg: String):
        """
        订阅 /target_3d，并只接受当前 target_id 对应的 ID。
        """
        if self.target_id is None:
            return

        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse /target_3d JSON: {exc}')
            return

        try:
            tag_id = int(data.get('id', -999999))
        except Exception:
            return

        if tag_id != int(self.target_id):
            return

        # Step21G：只要 /target_3d 消息里 id 对，就说明二维 AprilTag 检测已看到目标。
        # 即使深度无效 valid=false，也要记录 2D 可见。
        # 同时从 observe_only 的 u/v 补充 current_detection2d，
        # 避免 /detections 回调延迟、字段不兼容或瞬时丢包时 FAR_2D 无法接管。
        now = time.time()
        self.target2d_seen_time = now
        self.target2d_seen_count += 1

        try:
            obs_u = float(data.get('u', float('nan')))
            obs_v = float(data.get('v', float('nan')))
            obs_span = float(data.get('span_x', float('nan')))
            if math.isfinite(obs_u) and math.isfinite(obs_v):
                self.current_detection2d = {
                    'id': int(tag_id),
                    'u': obs_u,
                    'v': obs_v,
                    'decision_margin': float(data.get('decision_margin', 0.0)),
                    'span_x': obs_span,
                    'source': 'target_3d_observe_only',
                }
                self.last_detection2d_time = now
        except Exception:
            pass

        valid = bool(data.get('valid', False))
        if not valid:
            return

        try:
            x = float(data.get('x', float('nan')))
            z = float(data.get('z', float('nan')))
        except Exception:
            return

        if not math.isfinite(x) or not math.isfinite(z):
            return

        t = {
            'id': tag_id,
            'x': x,
            'z': z,
            'y': float(data.get('y', float('nan'))),
            'valid': valid,
            'distance_stage_by_z': data.get('distance_stage_by_z', 'UNKNOWN'),
            'lateral_stage_by_x': data.get('lateral_stage_by_x', 'UNKNOWN'),
            'lateral_control_zone_by_xz': data.get('lateral_control_zone_by_xz', 'UNKNOWN'),
            'lateral_control_hint': data.get('lateral_control_hint', 'UNKNOWN'),
            'arrived_xy_ok': bool(data.get('arrived_xy_ok', False)),
            'need_back_to_final_align': bool(data.get('need_back_to_final_align', False)),
            'final_align_back_target_z_m': float(data.get('final_align_back_target_z_m', self.back_target_z_m)),
            'valid_ratio': float(data.get('valid_ratio', float('nan'))),
            'u': float(data.get('u', float('nan'))),
            'v': float(data.get('v', float('nan'))),
            'span_x': float(data.get('span_x', float('nan'))),
            'stamp': float(data.get('stamp', time.time())),
        }

        now = time.time()
        self.current_target3d = t
        self.last_seen_time = now
        self.last_detection_time = now
        self.detection_seq += 1

        if self.waiting_after_pulse:
            if now - self.last_pulse_cmd_time >= self.post_pulse_settle_time:
                if self.detection_seq > self.post_pulse_start_seq:
                    self.post_pulse_frames.append(t.copy())
                    if len(self.post_pulse_frames) > 8:
                        self.post_pulse_frames = self.post_pulse_frames[-8:]

        if self.state in [State.NAV_TO_TAG, State.AVOID_REACQUIRE_TARGET]:
            self.target_seen_count += 1
            if self.target_seen_count >= self.min_seen_count:
                if not self.has_seen_target_once:
                    self.get_logger().info(
                        f'Target id={self.target_id} stable in /target_3d for '
                        f'{self.target_seen_count} frames. Motion enabled.'
                    )
                self.has_seen_target_once = True

        elif self.state in [State.SEARCH_HOME, State.RETURN_HOME]:
            self.home_seen_count += 1
            if self.home_seen_count >= self.min_seen_count:
                if not self.has_seen_home_once:
                    self.get_logger().info(
                        f'Home id={self.home_id} stable in /target_3d for '
                        f'{self.home_seen_count} frames. Return motion enabled.'
                    )
                self.has_seen_home_once = True

    # =========================
    # Step21：障碍物与 IMU 回调
    # =========================

    def obstacle_callback(self, msg: String):
        """
        接收 /obstacle_state。
        本状态机只使用它触发固定宏动作避障，不在这里直接发 /nav_cmd。
        """
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse /obstacle_state JSON: {exc}')
            return

        now = time.time()
        self.current_obstacle_state = data
        self.last_obstacle_time = now

        level = str(data.get('level', 'UNKNOWN')).upper()
        has_obstacle = bool(data.get('has_obstacle', False))
        free_side = str(data.get('free_side', 'UNKNOWN')).upper()

        if has_obstacle and level in self.bypass_trigger_levels and free_side in ['LEFT', 'RIGHT']:
            if free_side == self.obstacle_free_side_candidate:
                self.obstacle_free_side_stable_count += 1
            else:
                self.obstacle_free_side_candidate = free_side
                self.obstacle_free_side_stable_count = 1
        else:
            self.obstacle_free_side_candidate = 'UNKNOWN'
            self.obstacle_free_side_stable_count = 0

    def imu_callback(self, msg: Imu):
        if self.gyro_axis == 'x':
            w = float(msg.angular_velocity.x)
        elif self.gyro_axis == 'y':
            w = float(msg.angular_velocity.y)
        else:
            w = float(msg.angular_velocity.z)

        now = time.time()
        self.latest_gyro_w = w

        if self.avoid_stage == 'PRE_STOP':
            self.avoid_bias_samples.append(w)
            if len(self.avoid_bias_samples) > 80:
                self.avoid_bias_samples = self.avoid_bias_samples[-80:]

        if self.avoid_integrating:
            if self.avoid_last_imu_time is not None:
                dt = now - self.avoid_last_imu_time
                if 0.0 < dt < 0.2:
                    self.avoid_angle_rad += (w - self.avoid_gyro_bias) * dt
            self.avoid_last_imu_time = now

    def obstacle_state_fresh(self):
        if self.current_obstacle_state is None:
            return False
        if self.last_obstacle_time is None:
            return False
        return (time.time() - self.last_obstacle_time) <= self.obstacle_state_timeout

    def should_start_fixed_bypass(self):
        """
        只在去目标点 NAV_TO_TAG 阶段触发固定宏动作避障。
        RETURN_HOME、WAIT_CONFIRM、对接近距离均不触发。
        """
        if not self.enable_fixed_bypass:
            return False
        if self.state != State.NAV_TO_TAG:
            return False
        if self.target_id is None or int(self.target_id) == int(self.home_id):
            return False
        if not self.obstacle_state_fresh():
            return False
        if self.obstacle_free_side_stable_count < self.obstacle_free_side_confirm_frames:
            return False

        obs = self.current_obstacle_state or {}
        if obs.get('ok', True) is False:
            return False

        level = str(obs.get('level', 'UNKNOWN')).upper()
        has_obstacle = bool(obs.get('has_obstacle', False))
        free_side = str(obs.get('free_side', 'UNKNOWN')).upper()
        action_hint = str(obs.get('action_hint', '')).upper()

        if not has_obstacle or level not in self.bypass_trigger_levels:
            return False
        if free_side not in ['LEFT', 'RIGHT']:
            return False

        # target_3d_monitor 已经有目标排除逻辑；这里再加一道保险。
        if bool(obs.get('target_exclusion_active', False)):
            return False
        if action_hint.startswith('TARGET_DOCKING_IGNORE'):
            return False

        # 太接近目标点时不要绕障，避免把对接目标板当作普通障碍绕开。
        try:
            if self.current_target3d is not None and self.target3d_fresh():
                z = float(self.current_target3d.get('z', float('inf')))
                if math.isfinite(z) and z < self.bypass_ignore_target_z_below_m:
                    return False
        except Exception:
            pass

        self.start_fixed_bypass(free_side, level=level, obs=obs)
        return True

    def bypass_params_for_side(self, side: str):
        side = str(side).upper()
        if side == 'LEFT':
            return {
                'first_turn': 'LEFT',
                'second_turn': 'RIGHT',
                'first_target_deg': self.left_first_target_deg,
                'second_target_deg': self.left_second_target_deg,
                'lateral_steps': self.left_lateral_steps,
                'pass_steps': self.left_pass_steps,
                'forward_wait': self.left_forward_step_wait,
            }
        return {
            'first_turn': 'RIGHT',
            'second_turn': 'LEFT',
            'first_target_deg': self.right_first_target_deg,
            'second_target_deg': self.right_second_target_deg,
            'lateral_steps': self.right_lateral_steps,
            'pass_steps': self.right_pass_steps,
            'forward_wait': self.right_forward_step_wait,
        }

    def start_fixed_bypass(self, side: str, level: str = '', obs: dict = None):
        obs = obs or {}
        side = str(side).upper()
        params = self.bypass_params_for_side(side)

        self.state = State.AVOID_FIXED_BYPASS
        self.avoid_side = side
        self.avoid_stage = 'PRE_STOP'
        self.avoid_stage_start_time = time.time()
        self.avoid_bias_samples = []
        self.avoid_integrating = False
        self.avoid_angle_rad = 0.0
        self.avoid_last_imu_time = None
        self.avoid_forward_phase = 'IDLE'
        self.avoid_forward_done_steps = 0
        self.avoid_reacquire_start_time = None
        self.reset_pulse_wait()
        self.arrived_ok_count = 0
        self.publish_cmd('STOP')

        self.get_logger().warn(
            f'AVOID_FIXED_BYPASS ENTER side={side}, trigger_level={level}, '
            f'C={obs.get("center_near_m", None)}m, L={obs.get("left_near_m", None)}m, '
            f'R={obs.get("right_near_m", None)}m, free_side={obs.get("free_side", None)}. '
            f'Params: first={params["first_turn"]}/{params["first_target_deg"]:.1f}deg, '
            f'second={params["second_turn"]}/{params["second_target_deg"]:.1f}deg, '
            f'lat_steps={params["lateral_steps"]}, pass_steps={params["pass_steps"]}, '
            f'forward_wait={params["forward_wait"]:.2f}s.'
        )

    def current_avoid_angle_deg(self):
        return math.degrees(self.avoid_angle_rad)

    def start_avoid_turn(self, direction: str, target_deg: float, stage_name: str):
        self.avoid_stage = stage_name
        self.avoid_stage_start_time = time.time()
        self.avoid_turn_direction = str(direction).upper()
        self.avoid_turn_target_deg = abs(float(target_deg))
        self.avoid_angle_rad = 0.0
        self.avoid_last_imu_time = None
        self.avoid_last_turn_cmd_time = 0.0
        self.avoid_integrating = True

        self.get_logger().warn(
            f'AVOID_FIXED_BYPASS {stage_name}: turn={self.avoid_turn_direction}, '
            f'target={self.avoid_turn_target_deg:.1f}deg, bias={self.avoid_gyro_bias:.6f}'
        )

    def update_avoid_turn(self, next_stage: str):
        now = time.time()
        elapsed = now - self.avoid_stage_start_time
        angle = self.current_avoid_angle_deg()

        if abs(angle) >= self.avoid_turn_target_deg:
            self.avoid_integrating = False
            self.publish_cmd('STOP')
            self.get_logger().warn(
                f'AVOID_FIXED_BYPASS {self.avoid_stage} reached: '
                f'angle={angle:.1f}deg, elapsed={elapsed:.2f}s. Next={next_stage}'
            )
            if next_stage == 'LATERAL_FORWARD':
                self.start_avoid_forward(
                    total_steps=self.bypass_params_for_side(self.avoid_side)['lateral_steps'],
                    forward_wait=self.bypass_params_for_side(self.avoid_side)['forward_wait'],
                    stage_name='LATERAL_FORWARD'
                )
            elif next_stage == 'PASS_FORWARD':
                self.start_avoid_forward(
                    total_steps=self.bypass_params_for_side(self.avoid_side)['pass_steps'],
                    forward_wait=self.bypass_params_for_side(self.avoid_side)['forward_wait'],
                    stage_name='PASS_FORWARD'
                )
            return

        if elapsed > self.bypass_max_turn_sec:
            self.avoid_integrating = False
            self.publish_cmd('STOP')
            self.get_logger().warn(
                f'AVOID_FIXED_BYPASS {self.avoid_stage} timeout: '
                f'angle={angle:.1f}deg, elapsed={elapsed:.2f}s. Continue cautiously.'
            )
            if next_stage == 'LATERAL_FORWARD':
                self.start_avoid_forward(
                    total_steps=self.bypass_params_for_side(self.avoid_side)['lateral_steps'],
                    forward_wait=self.bypass_params_for_side(self.avoid_side)['forward_wait'],
                    stage_name='LATERAL_FORWARD'
                )
            else:
                self.start_avoid_forward(
                    total_steps=self.bypass_params_for_side(self.avoid_side)['pass_steps'],
                    forward_wait=self.bypass_params_for_side(self.avoid_side)['forward_wait'],
                    stage_name='PASS_FORWARD'
                )
            return

        if now - self.avoid_last_turn_cmd_time >= self.bypass_turn_cmd_interval:
            cmd = 'SEARCH_LEFT' if self.avoid_turn_direction == 'LEFT' else 'SEARCH_RIGHT'
            self.publish_cmd(cmd)
            self.avoid_last_turn_cmd_time = now

    def start_avoid_forward(self, total_steps: int, forward_wait: float, stage_name: str):
        self.avoid_stage = stage_name
        self.avoid_stage_start_time = time.time()
        self.avoid_forward_total_steps = int(total_steps)
        self.avoid_forward_done_steps = 0
        self.avoid_forward_wait = float(forward_wait)
        self.avoid_forward_phase = 'SEND'
        self.avoid_forward_phase_start_time = time.time()
        self.publish_cmd('STOP')
        self.get_logger().warn(
            f'AVOID_FIXED_BYPASS {stage_name}: FORWARD_STEP x {self.avoid_forward_total_steps}, '
            f'wait={self.avoid_forward_wait:.2f}s'
        )

    def update_avoid_forward(self, next_stage: str):
        now = time.time()

        if self.avoid_forward_done_steps >= self.avoid_forward_total_steps:
            self.publish_cmd('STOP')
            self.get_logger().warn(
                f'AVOID_FIXED_BYPASS {self.avoid_stage} done: '
                f'{self.avoid_forward_done_steps}/{self.avoid_forward_total_steps}. Next={next_stage}'
            )
            params = self.bypass_params_for_side(self.avoid_side)
            if next_stage == 'SECOND_TURN':
                self.start_avoid_turn(
                    params['second_turn'],
                    params['second_target_deg'],
                    'SECOND_TURN'
                )
            elif next_stage == 'DONE':
                self.avoid_stage = 'DONE'
                self.avoid_stage_start_time = time.time()
                self.publish_cmd('STOP')
            return

        if self.avoid_forward_phase == 'SEND':
            self.publish_cmd('FORWARD_STEP')
            self.avoid_forward_phase = 'MOVING'
            self.avoid_forward_phase_start_time = now
            self.get_logger().warn(
                f'AVOID_FIXED_BYPASS {self.avoid_stage}: '
                f'FORWARD_STEP {self.avoid_forward_done_steps + 1}/{self.avoid_forward_total_steps}'
            )
            return

        if self.avoid_forward_phase == 'MOVING':
            if now - self.avoid_forward_phase_start_time >= self.avoid_forward_wait:
                self.publish_cmd('STOP')
                self.avoid_forward_phase = 'STOP_SETTLE'
                self.avoid_forward_phase_start_time = now
            return

        if self.avoid_forward_phase == 'STOP_SETTLE':
            self.publish_cmd('STOP')
            if now - self.avoid_forward_phase_start_time >= self.bypass_stop_settle_time:
                self.avoid_forward_done_steps += 1
                self.avoid_forward_phase = 'SEND'
                self.avoid_forward_phase_start_time = now
            return

    def handle_avoid_fixed_bypass(self):
        self.publish_target3d_target_id(force=False)
        now = time.time()
        params = self.bypass_params_for_side(self.avoid_side)

        if self.avoid_stage == 'PRE_STOP':
            self.publish_cmd('STOP')
            if now - self.avoid_stage_start_time >= self.bypass_pre_stop_time:
                if len(self.avoid_bias_samples) >= 5:
                    self.avoid_gyro_bias = float(median(self.avoid_bias_samples))
                elif self.latest_gyro_w is not None:
                    self.avoid_gyro_bias = float(self.latest_gyro_w)
                else:
                    self.avoid_gyro_bias = 0.0

                self.start_avoid_turn(
                    params['first_turn'],
                    params['first_target_deg'],
                    'FIRST_TURN'
                )
            return

        if self.avoid_stage == 'FIRST_TURN':
            self.update_avoid_turn(next_stage='LATERAL_FORWARD')
            return

        if self.avoid_stage == 'LATERAL_FORWARD':
            self.update_avoid_forward(next_stage='SECOND_TURN')
            return

        if self.avoid_stage == 'SECOND_TURN':
            self.update_avoid_turn(next_stage='PASS_FORWARD')
            return

        if self.avoid_stage == 'PASS_FORWARD':
            self.update_avoid_forward(next_stage='DONE')
            return

        if self.avoid_stage == 'DONE':
            self.publish_cmd('STOP')
            if now - self.avoid_stage_start_time >= self.bypass_final_stop_time:
                self.current_target3d = None
                self.last_seen_time = None
                self.has_seen_target_once = False
                self.target_seen_count = 0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.avoid_reacquire_start_time = time.time()
                self.avoid_last_reacquire_cmd_time = 0.0
                self.avoid_reacquire_search_pulses = 0
                self.state = State.AVOID_REACQUIRE_TARGET
                self.get_logger().warn(
                    'AVOID_FIXED_BYPASS DONE. STATE=AVOID_REACQUIRE_TARGET. '
                    'Pause normal AprilTag navigation until target is reacquired.'
                )
            return

        self.publish_cmd('STOP')
        self.get_logger().warn(f'Unknown avoid_stage={self.avoid_stage}. STATE=SAFE_STOP')
        self.state = State.SAFE_STOP

    def handle_avoid_reacquire_target(self):
        # Step21C FIXED: bounded reacquire after fixed bypass.
        # 1) Avoid infinite SEARCH_LEFT after bypass.
        # 2) LEFT bypass searches RIGHT first; RIGHT bypass searches LEFT first.
        # 3) OUT_OF_RANGE / DEPTH_INVALID / NaN target_3d must not count as success.
        # 4) Timeout returns to NAV_TO_TAG waiting mode, not SAFE_STOP.
        now = time.time()
        self.publish_target3d_target_id(force=False)

        if self.avoid_reacquire_start_time is None:
            self.avoid_reacquire_start_time = now
            self.avoid_last_reacquire_cmd_time = 0.0
            self.avoid_reacquire_search_pulses = 0

        if self.target3d_fresh() and self.current_target3d is not None:
            try:
                tid = int(self.current_target3d.get('id', -999))
                x = float(self.current_target3d.get('x', float('nan')))
                z = float(self.current_target3d.get('z', float('nan')))
                stage = str(self.current_target3d.get('distance_stage_by_z', 'UNKNOWN')).upper()
                valid = bool(self.current_target3d.get('valid', True))

                geometry_ok = (
                    tid == int(self.target_id)
                    and valid
                    and math.isfinite(x)
                    and math.isfinite(z)
                    and stage not in ['DEPTH_INVALID', 'OUT_OF_RANGE', 'UNKNOWN']
                    and 0.20 <= z <= 3.20
                    and abs(x) <= 1.20
                )

                if geometry_ok:
                    self.state = State.NAV_TO_TAG
                    self.has_seen_target_once = True
                    self.target_seen_count = max(self.target_seen_count, self.min_seen_count)
                    self.last_seen_time = now
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.publish_cmd('STOP')
                    self.get_logger().warn(
                        f'AVOID_REACQUIRE_TARGET success. X={x:.3f}m, Z={z:.3f}m, '
                        f'stage={stage}. STATE=NAV_TO_TAG.'
                    )
                    return

                if tid == int(self.target_id):
                    self.get_logger().info(
                        f'AVOID_REACQUIRE_TARGET sees tag but not usable yet: '
                        f'X={x:.3f}, Z={z:.3f}, stage={stage}, valid={valid}. Continue bounded search.'
                    )
            except Exception as exc:
                self.get_logger().info(f'AVOID_REACQUIRE_TARGET parse target3d failed: {exc}')

        elapsed = now - self.avoid_reacquire_start_time
        max_pulses = 8
        max_time = 10.0

        if str(self.avoid_side).upper() == 'LEFT':
            search_cmd = 'SEARCH_RIGHT'
        else:
            search_cmd = 'SEARCH_LEFT'

        if elapsed > max_time or getattr(self, 'avoid_reacquire_search_pulses', 0) >= max_pulses:
            self.publish_cmd('STOP')
            self.current_target3d = None
            self.last_seen_time = None
            self.has_seen_target_once = False
            self.target_seen_count = 0
            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.state = State.NAV_TO_TAG

            self.get_logger().warn(
                f'AVOID_REACQUIRE_TARGET bounded search ended: '
                f'pulses={getattr(self, "avoid_reacquire_search_pulses", 0)}/{max_pulses}, '
                f'elapsed={elapsed:.1f}s. STOP and STATE=NAV_TO_TAG waiting target id={self.target_id}.'
            )
            return

        if now - self.avoid_last_reacquire_cmd_time >= self.bypass_reacquire_cmd_interval:
            self.publish_cmd(search_cmd)
            self.avoid_last_reacquire_cmd_time = now
            self.avoid_reacquire_search_pulses = getattr(self, 'avoid_reacquire_search_pulses', 0) + 1
            self.get_logger().info(
                f'AVOID_REACQUIRE_TARGET: {search_cmd}, '
                f'pulse={self.avoid_reacquire_search_pulses}/{max_pulses}, '
                f'elapsed={elapsed:.1f}s. Waiting usable target id={self.target_id}.'
            )
        else:
            self.publish_cmd('STOP')

    def publish_pulse_cmd(self, text: str):
        """
        发布短动作命令。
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

        # 发完动作后清空旧目标，避免下一轮拿动作前的旧 X/Z 决策。
        self.current_target3d = None

        self.get_logger().info(
            f'Publish pulse cmd: {text}. '
            f'Waiting settle={self.post_pulse_settle_time}s and '
            f'{self.post_pulse_need_frames} fresh /target_3d frames.'
        )

        return True

    def wait_after_pulse_if_needed(self):
        """
        短动作后等待车体稳定，并用多帧 /target_3d 中位数作为下一次决策输入。
        """
        if not self.waiting_after_pulse:
            return False

        now = time.time()
        self.publish_cmd('STOP')

        if self.tag_lost_too_long():
            self.state = State.SAFE_STOP
            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.get_logger().warn('/target_3d lost after pulse motion. STATE=SAFE_STOP')
            return True

        if now - self.last_pulse_cmd_time < self.post_pulse_settle_time:
            return True

        if len(self.post_pulse_frames) < self.post_pulse_need_frames:
            return True

        x_values = [f['x'] for f in self.post_pulse_frames]
        z_values = [f['z'] for f in self.post_pulse_frames]
        u_values = [f['u'] for f in self.post_pulse_frames]
        v_values = [f['v'] for f in self.post_pulse_frames]
        valid_ratio_values = [
            f['valid_ratio'] for f in self.post_pulse_frames
            if math.isfinite(f.get('valid_ratio', float('nan')))
        ]

        stable = self.post_pulse_frames[-1].copy()
        stable['x'] = float(median(x_values))
        stable['z'] = float(median(z_values))
        stable['u'] = float(median(u_values)) if u_values else float('nan')
        stable['v'] = float(median(v_values)) if v_values else float('nan')
        if valid_ratio_values:
            stable['valid_ratio'] = float(median(valid_ratio_values))

        # 根据稳定后的 X/Z 重算到达和倒车判断，避免沿用最后一帧旧字段。
        stable = self.refresh_target3d_decision_fields(stable)

        self.current_target3d = stable
        self.waiting_after_pulse = False
        self.post_pulse_frames = []

        self.get_logger().info(
            f'Post-pulse stable /target_3d: '
            f'X={stable["x"]:.3f}m, Z={stable["z"]:.3f}m, '
            f'stage={stable["distance_stage_by_z"]}, '
            f'zone={stable["lateral_control_zone_by_xz"]}, '
            f'valid_ratio={stable.get("valid_ratio", float("nan")):.2f}, '
            f'frames={self.post_pulse_need_frames}.'
        )

        return False

    # =========================
    # X/Z 判断
    # =========================

    def stage_by_z(self, z: float):
        if not math.isfinite(z):
            return 'DEPTH_INVALID'
        if z > 4.20:
            return 'OUT_OF_RANGE'
        if z > 1.00:
            return 'APPROACH'
        if z > 0.55:
            return 'BUFFER'
        if z > 0.40:
            return 'FINAL_ALIGN'
        if z >= 0.32:
            return 'ARRIVED'
        return 'TOO_CLOSE'

    def forward_x_limit_by_z(self, z: float):
        """
        Step21G 分段前进阈值。

        只决定“是否允许 FORWARD_STEP”，不决定最终到达。
        设计原则：
            Z 越远，允许的横向误差越大；
            Z 越近，横向误差必须越严格。
        """
        if not math.isfinite(z):
            return None
        if z > 4.20:
            return None
        if z > 3.00:
            return 0.50
        if z > 2.00:
            return 0.40
        if z > 1.00:
            return 0.30
        if z > 0.55:
            return 0.15
        return None

    def refresh_target3d_decision_fields(self, t: dict):
        x = float(t['x'])
        z = float(t['z'])
        ax = abs(x)

        stage = self.stage_by_z(z)
        t['distance_stage_by_z'] = stage
        t['arrived_xy_ok'] = (stage == 'ARRIVED' and ax <= self.arrived_x_limit)
        t['need_back_to_final_align'] = (stage == 'ARRIVED' and ax > self.arrived_x_limit)

        if stage == 'DEPTH_INVALID':
            t['lateral_control_zone_by_xz'] = 'DEPTH_INVALID_USE_FAR_2D_IF_VISIBLE'
        elif stage == 'OUT_OF_RANGE':
            t['lateral_control_zone_by_xz'] = 'OUT_OF_RANGE_USE_FAR_2D_IF_VISIBLE'
        elif stage == 'TOO_CLOSE':
            t['lateral_control_zone_by_xz'] = 'TOO_CLOSE_BACKWARD_REQUIRED'
        elif t['arrived_xy_ok']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_LATERAL_OK'
        elif t['need_back_to_final_align']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_Z_BUT_LATERAL_NOT_ALIGNED'
        elif stage == 'FINAL_ALIGN':
            # 0.40m < Z <= 0.55m：严格 FINAL_ALIGN。
            # 只有 |X|<=0.05m 才允许向前贴近；否则先横向微调。
            if ax <= self.arrived_x_limit:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_READY_TO_FORWARD'
            elif ax <= self.final_align_hard_x_limit:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_CORRECT_LATERAL'
            else:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_LATERAL_TOO_LARGE'
        elif stage in ['BUFFER', 'APPROACH']:
            limit = self.forward_x_limit_by_z(z)
            if limit is not None and ax <= limit:
                t['lateral_control_zone_by_xz'] = (
                    f'{stage}_SEGMENT_FORWARD_OK_X_LIMIT_{limit:.2f}M'
                )
            else:
                t['lateral_control_zone_by_xz'] = (
                    f'{stage}_SEGMENT_CORRECT_X_BEFORE_FORWARD'
                )
        else:
            t['lateral_control_zone_by_xz'] = 'UNKNOWN'

        return t

    def lateral_cmd_by_x(self, x: float):
        """
        X > 0 表示 AprilTag 在相机右侧。
        当前采用：
            X > 0 → MICRO_RIGHT
            X < 0 → MICRO_LEFT

        必须实车验证。
        如果发现方向越修越偏，只需要交换这里两个返回值。
        """
        if x > 0:
            return 'MICRO_RIGHT'
        return 'MICRO_LEFT'

    def decide_nav_cmd_by_target3d(self, t: dict):
        """
        根据 /target_3d 的 X/Z 决定底盘命令。

        Step21G 分段逻辑：

            Z > 3.0 m:
                |X| ≤ 0.50 m 允许 FORWARD_STEP

            2.0 m < Z ≤ 3.0 m:
                |X| ≤ 0.40 m 允许 FORWARD_STEP

            1.0 m < Z ≤ 2.0 m:
                |X| ≤ 0.30 m 允许 FORWARD_STEP

            0.55 m < Z ≤ 1.0 m:
                |X| ≤ 0.15 m 允许 FORWARD_STEP

            0.40 m < Z ≤ 0.55 m:
                严格 FINAL_ALIGN，只有 |X|≤0.05 m 才 MICRO_FORWARD

            0.32 m ≤ Z ≤ 0.40 m:
                |X|≤0.05 m 才到达

            Z > 4.2 m 或深度无效:
                交给 FAR_2D_GUIDANCE
        """
        if not t.get('valid', False):
            return 'STOP', 'INVALID', False, False, True

        x = float(t['x'])
        z = float(t['z'])

        if not math.isfinite(x) or not math.isfinite(z):
            return 'STOP', 'INVALID_XZ', False, False, True

        # 重算一次，确保使用最新 X/Z。
        t = self.refresh_target3d_decision_fields(t)

        stage = t['distance_stage_by_z']
        ax = abs(x)

        # 深度无效 / 超深度范围：不由 3D 决策前进，外层 bad_alignment 分支会尝试 FAR_2D。
        if stage in ['DEPTH_INVALID', 'OUT_OF_RANGE']:
            return 'STOP', stage, False, False, True

        if t.get('need_back_to_final_align', False):
            return 'MICRO_BACKWARD', 'BACK_TO_FINAL_ALIGN', False, True, False

        if t.get('arrived_xy_ok', False):
            return 'STOP', 'ARRIVED_CANDIDATE', True, False, False

        if stage == 'TOO_CLOSE':
            return 'MICRO_BACKWARD', 'TOO_CLOSE_BACKWARD', False, True, False

        # 0.40m < Z <= 0.55m：严格 FINAL_ALIGN。
        if stage == 'FINAL_ALIGN':
            if ax <= self.arrived_x_limit:
                return 'MICRO_FORWARD', 'FINAL_ALIGN_FORWARD_STRICT', False, False, False
            if ax <= self.final_align_hard_x_limit:
                return self.lateral_cmd_by_x(x), 'FINAL_ALIGN_CORRECT_X_STRICT', False, False, False
            return 'STOP', 'FINAL_ALIGN_BAD_X', False, False, True

        # 0.55m < Z <= 4.20m：按 Z 分段决定是否允许前进。
        if stage in ['BUFFER', 'APPROACH']:
            limit = self.forward_x_limit_by_z(z)

            if limit is not None and ax <= limit:
                return 'FORWARD_STEP', f'{stage}_SEGMENT_FORWARD', False, False, False

            # 3D 有效时，不因为横向偏差大而直接 STOP；
            # 应使用真实 X/Z 进行横向修正，直到进入对应 Z 分段的前进窗口。
            return self.lateral_cmd_by_x(x), f'{stage}_SEGMENT_CORRECT_X', False, False, False

        return 'STOP', 'UNKNOWN', False, False, True

    def handle_nav_logic(self, is_return: bool = False):
        prefix = 'RETURN ' if is_return else ''

        self.publish_target3d_target_id(force=False)

        if self.wait_after_pulse_if_needed():
            return

        # FAR_2D_GUIDANCE:
        # 远距离或深度无效时，不应该“看到二维 Tag 后原地等 3D”。
        # 正确逻辑是：
        #   1) 二维 Tag 不可见：原地扫描；
        #   2) 二维 Tag 可见但 /target_3d 不可用：用二维像素偏差粗导航；
        #   3) /target_3d 可用：自动进入后面的三维 X/Z 精导航。
        if not is_return and not self.target3d_fresh():
            # Step21G：目标获取阶段优先级：
            #   1) 2D 也看不到：SEARCH_LEFT 原地找 AprilTag；
            #   2) 3D 不可靠但 2D 看得到：FAR_2D_GUIDANCE；
            #   3) 只有进入正常导航后，才允许 fixed bypass 插队。
            # 否则“找 ID2”会被障碍物固定绕障打断，表现为乱转。
            now = time.time()

            if self.handle_far_2d_guidance(State.NAV_TO_TAG):
                return

            if not self.target2d_fresh():
                if now - self.target_acquire_last_search_cmd_time >= self.target_acquire_search_cmd_interval:
                    self.publish_cmd(self.target_acquire_search_cmd)
                    self.target_acquire_last_search_cmd_time = now
                    self.get_logger().info(
                        f'TARGET_ACQUIRE_2D: no 2D tag id={self.target_id}. '
                        f'Publish {self.target_acquire_search_cmd} to scan.'
                    )
                else:
                    self.publish_cmd('STOP')
                return

            # 兼容兜底：如果只有 /target_3d 的 observe_only 消息提示 2D 可见、
            # 但 /detections 回调没有进来，则不能盲目前进，只能停住并提示检查 /detections。
            self.publish_cmd('STOP')
            self.log_waiting(
                f'TARGET_ACQUIRE_2D: tag id={self.target_id} visible only via /target_3d observe_only, '
                f'but no fresh /detections for FAR_2D guidance. Check /detections topic.',
                interval=1.0
            )
            return

        if not self.target3d_fresh():
            if is_return:
                if not self.has_seen_home_once:
                    self.log_waiting('Waiting for home tag id=0 in /target_3d...')
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.get_logger().warn('Home /target_3d lost too long in RETURN_HOME. STATE=SAFE_STOP')
                return

            else:
                if not self.has_seen_target_once:
                    self.log_waiting(f'Waiting for target id={self.target_id} in /target_3d...')
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.get_logger().warn('Target /target_3d lost too long in NAV_TO_TAG. STATE=SAFE_STOP')
                return

        if is_return:
            if not self.has_seen_home_once:
                self.log_waiting(
                    f'Home target3d detected, stabilizing '
                    f'({self.home_seen_count}/{self.min_seen_count})...'
                )
                return
        else:
            if not self.has_seen_target_once:
                self.log_waiting(
                    f'Target target3d detected, stabilizing '
                    f'({self.target_seen_count}/{self.min_seen_count})...'
                )
                return

        if (not is_return) and self.should_start_fixed_bypass():
            return

        t = self.current_target3d
        cmd, phase, arrived, need_back, bad_alignment = self.decide_nav_cmd_by_target3d(t)

        self.get_logger().info(
            f'{prefix}TARGET3D DECISION phase={phase}, cmd={cmd}, '
            f'id={t["id"]}, X={t["x"]:.3f}m, Z={t["z"]:.3f}m, '
            f'distance_stage={t["distance_stage_by_z"]}, '
            f'lateral_stage={t.get("lateral_stage_by_x", "UNKNOWN")}, '
            f'zone={t["lateral_control_zone_by_xz"]}, '
            f'arrived_count={self.arrived_ok_count}/{self.arrived_confirm_frames}'
        )

        if arrived:
            self.arrived_ok_count += 1
            self.publish_cmd('STOP')

            if self.arrived_ok_count >= self.arrived_confirm_frames:
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0

                if is_return:
                    self.state = State.IDLE
                    self.target_id = None
                    self.get_logger().info('Home arrived. STATE=IDLE')
                else:
                    self.state = State.WAIT_CONFIRM
                    self.get_logger().info('Target arrived. STATE=WAIT_CONFIRM')
            return

        self.arrived_ok_count = 0

        if need_back:
            self.state = State.BACK_TO_FINAL_ALIGN
            self.back_recover_steps = 0
            self.back_return_mode = bool(is_return)
            self.reset_pulse_wait()
            self.publish_cmd('STOP')
            self.get_logger().warn(
                f'{prefix}ARRIVED_Z but X not aligned. '
                f'Enter BACK_TO_FINAL_ALIGN, target_z≈{self.back_target_z_m:.2f}m'
            )
            return

        if bad_alignment:
            # Z > 4.2m 或深度无效：3D 不可靠，但 2D 可见时继续 FAR_2D_GUIDANCE。
            # 注意：APPROACH/BUTTON 阶段的大横向偏差已在 decide_nav_cmd_by_target3d()
            # 中改为 SEGMENT_CORRECT_X，不再走 STOP。
            if (not is_return) and phase in ['DEPTH_INVALID', 'OUT_OF_RANGE', 'INVALID', 'INVALID_XZ'] and self.handle_far_2d_guidance(
                State.NAV_TO_TAG,
                allow_with_target3d=True
            ):
                return

            self.publish_cmd('STOP')
            self.get_logger().warn(
                f'{prefix}Bad alignment or out of control zone. '
                f'cmd=STOP, phase={phase}, X={t["x"]:.3f}, Z={t["z"]:.3f}'
            )
            return

        if cmd in ['MICRO_LEFT', 'MICRO_RIGHT', 'MICRO_FORWARD', 'MICRO_BACKWARD', 'FORWARD_STEP', 'SEARCH_LEFT', 'SEARCH_RIGHT']:
            self.publish_pulse_cmd(cmd)
        else:
            self.publish_cmd(cmd)

    def handle_back_to_final_align(self):
        self.publish_state()
        self.publish_target3d_target_id(force=False)

        if self.wait_after_pulse_if_needed():
            return

        if not self.target3d_fresh():
            self.publish_cmd('STOP')
            return

        t = self.current_target3d
        z = float(t['z'])
        target_z = float(t.get('final_align_back_target_z_m', self.back_target_z_m))

        if z >= target_z:
            self.publish_cmd('STOP')
            self.back_recover_steps = 0
            self.arrived_ok_count = 0
            self.state = State.RETURN_HOME if self.back_return_mode else State.NAV_TO_TAG
            self.get_logger().info(
                f'Back recovery done. z={z:.3f} >= {target_z:.3f}. '
                f'Return to {self.state.name}.'
            )
            return

        if self.back_recover_steps >= self.back_recover_max_steps:
            self.publish_cmd('STOP')
            self.back_recover_steps = 0
            self.arrived_ok_count = 0
            self.state = State.RETURN_HOME if self.back_return_mode else State.NAV_TO_TAG
            self.get_logger().warn(
                f'Back recovery step limit reached. z={z:.3f}. '
                f'Return to {self.state.name} cautiously.'
            )
            return

        published = self.publish_pulse_cmd('MICRO_BACKWARD')
        if published:
            self.back_recover_steps += 1
            self.get_logger().info(
                f'BACK_TO_FINAL_ALIGN: MICRO_BACKWARD '
                f'{self.back_recover_steps}/{self.back_recover_max_steps}, '
                f'z={z:.3f}, target_z={target_z:.3f}'
            )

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
                    self.arrived_ok_count = 0
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
            return

        if self.state == State.DELIVERY_DONE:
            self.publish_cmd('STOP')

            if self.target_id != self.home_id:
                self.target_id = self.home_id
                self.current_target3d = None
                self.last_seen_time = None
                self.return_start_time = None
                self.has_seen_home_once = False
                self.home_seen_count = 0
                self.last_wait_log_time = 0.0
                self.search_home_start_time = time.time()
                self.last_search_cmd_time = 0.0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.publish_target3d_target_id(force=True)
                self.state = State.SEARCH_HOME
                self.get_logger().info(
                    'STATE=SEARCH_HOME. Switch target_id=0 and start scanning for home tag.'
                )
            else:
                self.state = State.IDLE
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.get_logger().info('STATE=IDLE')
            return

        if self.state == State.SEARCH_HOME:
            now = time.time()
            self.publish_target3d_target_id(force=False)

            if self.has_seen_home_once:
                self.publish_cmd('STOP')
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.state = State.RETURN_HOME
                self.get_logger().info(
                    'Home id=0 detected stably in /target_3d. '
                    'STATE=RETURN_HOME. Start target3d return navigation.'
                )
                return

            if self.search_home_start_time is not None:
                if now - self.search_home_start_time > self.search_home_timeout:
                    self.publish_cmd('STOP')
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.get_logger().warn(
                        f'SEARCH_HOME timeout (>{self.search_home_timeout:.1f}s). '
                        'Cannot find home id=0 in /target_3d. STATE=SAFE_STOP'
                    )
                    return

            if now - self.last_search_cmd_time >= self.search_cmd_interval:
                self.publish_cmd(self.search_cmd)
                self.last_search_cmd_time = now
                self.get_logger().info(
                    f'[SEARCH_HOME] cmd={self.search_cmd}. Scanning for home id=0...'
                )
            else:
                self.publish_cmd('STOP')

            return

        if self.state == State.RETURN_HOME:
            self.handle_nav_logic(is_return=True)
            return

        if self.state == State.BACK_TO_FINAL_ALIGN:
            self.handle_back_to_final_align()
            return

        if self.state == State.AVOID_FIXED_BYPASS:
            self.handle_avoid_fixed_bypass()
            return

        if self.state == State.AVOID_REACQUIRE_TARGET:
            self.handle_avoid_reacquire_target()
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
