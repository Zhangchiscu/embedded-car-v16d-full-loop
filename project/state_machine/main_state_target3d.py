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
    → WAIT_HOME_VISIBLE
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
        进入 WAIT_HOME_VISIBLE，停车等待 ID0 进入视野；
        找到 ID0 后进入 RETURN_HOME；
        使用 /target_3d 导航回 home。

【重要前提】

1. target_3d_monitor.py 必须是支持动态 ID 的版本；
2. 底盘执行层必须支持以下 /nav_cmd：
       STOP
       FORWARD_STEP
       FORWARD_SLOW
       MICRO_FORWARD
       MICRO_LEFT
       MICRO_RIGHT
       MICRO_BACKWARD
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


class State(Enum):
    IDLE = 0
    NAV_TO_TAG = 1
    WAIT_CONFIRM = 2
    DELIVERY_DONE = 3
    WAIT_HOME_VISIBLE = 4
    SEARCH_HOME = 4  # Legacy alias; published name is WAIT_HOME_VISIBLE.
    RETURN_HOME = 5
    BACK_TO_FINAL_ALIGN = 6
    SAFE_STOP = 7
    WAIT_TARGET_VISIBLE = 8
    REACQUIRE_TARGET = 8  # Legacy alias; published name is WAIT_TARGET_VISIBLE.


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
        # target_3d_monitor already requires six stable frames.
        self.min_seen_count = 1

        self.last_wait_log_time = 0.0

        # =========================
        # 障碍物状态，只做 STOP 优先级保护
        # obstacle_monitor.py 发布 /obstacle_state(JSON)
        # 第一阶段：level == STOP 时暂停导航，避免撞障碍物。
        # =========================
        # 机械臂上车后，深度视觉避障会把机械臂/线束/夹爪误判为障碍物，
        # 导致 OBSTACLE HOLD 抢占 AprilTag 导航。比赛闭环阶段默认关闭视觉避障，
        # 只保留 AprilTag / target_3d 导航。
        self.enable_obstacle_guard = False
        self.current_obstacle_state = None
        self.last_obstacle_time = None
        self.obstacle_state_timeout = 0.60
        self.last_obstacle_log_time = 0.0
        # 第四步：obstacle STOP 粘滞停车。
        # 一次 STOP 触发后保持一段时间，防止视觉抖动期间状态机继续发前进/转向命令。
        self.obstacle_hold_duration = 2.00
        self.obstacle_hold_until = 0.0
        self.obstacle_hold_active = False
        self.obstacle_clear_stable_count = 0

        # =========================
        # /target_3d 新鲜度
        # =========================
        self.target3d_timeout = 0.8

        # =========================
        # SEARCH_HOME 参数
        # =========================
        self.search_home_start_time = None
        self.search_home_timeout = 120.0
        self.last_search_cmd_time = 0.0
        self.search_cmd_interval = 1.60
        self.search_cmd = 'SEARCH_LEFT'

        # =========================
        # FAR 2D GUIDANCE 参数
        # 深度无效 / 超范围但二维 AprilTag 仍可见时，用图像中心偏差远距离粗引导。
        # 图像宽度按 1280 处理，中心约 640 px。
        # 260 px 是远距离宽容区，等效横向范围明显大于 4m 处 0.50m。
        # 最终停车仍由 3D ARRIVED 阈值控制。
        # =========================
        self.far_2d_center_x_px = 640.0  # fallback only
        self.body_u_constant_px = 625.01
        self.body_u_inverse_z_px_m = 20.49
        self.span_distance_scale_m_px = 78.39
        self.span_distance_offset_m = -0.0287
        self.body_x_deadband_m = 0.05
        self.far_2d_deadband_px = 20.0
        self.fx_for_2d_px = 690.9
        # 2D fallback 只允许远/中距离粗导航。近距离必须回到 3D / close docking visual。
        self.far_2d_min_forward_z_m = 1.20
        self.far_2d_max_forward_z_m = 5.00
        # Must be verified with the actual chassis node before full closed loop.
        self.cmd_u_decrease = 'MICRO_LEFT'
        self.cmd_u_increase = 'MICRO_RIGHT'
        self.far_2d_cmd_interval = 3.50
        self.detection2d_timeout = 1.20
        self.current_detection2d = None
        self.last_detection2d_time = None
        self.last_far_2d_cmd_time = 0.0

        # REACQUIRE_TARGET 中的 2D 居中锁定。
        # 看到目标边缘后，先禁止 SEARCH，只允许 MICRO_LEFT/RIGHT 把目标拉回中心。
        self.reacquire_center_hold_sec = 2.80
        self.reacquire_center_until = 0.0
        self.reacquire_center_cmd_interval = 0.80
        self.reacquire_center_gate_px = 80.0
        self.target3d_reacquire_min_span_px = 35.0

        # =========================
        # REACQUIRE_TARGET 参数
        # 目标丢失后，不直接 SAFE_STOP，而是原地旋转搜索当前 target_id。
        # 找回则回到原导航状态；120 秒仍找不到才 SAFE_STOP。
        # =========================
        self.reacquire_timeout = 120.0
        self.reacquire_start_time = None
        self.reacquire_return_state = None

        # REACQUIRE_TARGET 中，第一次看到 AprilTag 后先停车静止采样。
        # 远距离小码边运动边采样会导致 u 抖动和过冲。
        self.reacquire_2d_stop_settle_sec = 1.30
        self.reacquire_2d_settle_active = False
        self.reacquire_2d_settled = False
        self.reacquire_2d_stop_until = 0.0
        self.reacquire_2d_sample_count = 0
        self.reacquire_2d_u_sum = 0.0
        self.reacquire_2d_v_sum = 0.0
        self.last_reacquire_cmd_time = 0.0
        # Step15: REACQUIRE_TARGET 中一旦 target_3d_callback 扫到目标，立即 STOP settle。
        self.reacquire_hit_stop_duration = 0.45
        self.reacquire_hit_stop_until = 0.0
        self.reacquire_cmd_interval = self.search_cmd_interval
        self.reacquire_cmd = 'SEARCH_LEFT'

        # =========================
        # 短动作命令控制
        # =========================
        self.last_pulse_cmd_time = 0.0
        self.last_pulse_cmd = None
        self.waiting_after_pulse = False

        self.post_pulse_settle_time = 3.20
        self.post_pulse_need_frames = 3

        self.last_detection_time = None
        self.detection_seq = 0
        self.post_pulse_start_seq = 0
        self.post_pulse_frames = []

        self.pulse_cmd_interval = 0.30

        # =========================
        # 超时参数
        # =========================
        self.lost_timeout = 2.0
        # WAIT_CONFIRM 不设自动超时。<=0 表示永久等待抓取结果。
        self.wait_timeout = 0.0

        # =========================
        # X/Z 控制阈值
        # 来自 Gemini 336 横向视野边界标定和最终停车分析
        # =========================
        self.arrived_x_limit = 0.05
        # 第九步：WAIT_CONFIRM 距离只保留上限，不再保留下限。
        # 只要已经足够近，就允许进入 WAIT_CONFIRM；过近不再强制 BACKWARD。
        self.wait_confirm_z_upper_m = 0.40
        self.wait_confirm_x_limit = 0.05
        # Step13: 近距离 AprilTag 偏左/偏右时的低频微转修正。
        self.docking_visual_correction_interval = 0.85
        self.last_docking_visual_correction_time = 0.0
        self.final_align_x_limit = 0.12
        self.final_align_hard_x_limit = 0.20
        self.final_align_forward_x_limit = 0.08
        self.buffer_x_limit = 0.25
        self.approach_x_limit = 0.60
        self.search_x_limit = 1.00

        # 远 / 中距离允许前进的横向阈值。
        # 注意：这不是最终到达验收阈值，只影响 APPROACH / BUFFER 阶段是否优先前进。
        # ARRIVED 最终停车仍然使用 arrived_x_limit = 0.05 m。
        self.approach_forward_x_limit = 0.30
        # 更远距离时，允许更大的横向偏差先前进，提高接近效率。
        # Z > 2m: |X| <= 0.40m 允许前进
        # Z > 3m: |X| <= 0.50m 允许前进
        self.approach_far2_forward_x_limit = 0.40
        self.approach_far3_forward_x_limit = 0.50

        # 超远距离允许前进的横向阈值。
        # Z > 2.00 m 时，允许 |X| <= 0.40 m 继续前进，提高远距离接近效率。
        self.far_approach_z_m = 2.00
        self.far_approach_forward_x_limit = 0.40
        self.buffer_forward_x_limit = 0.15

        self.back_target_z_m = 0.47
        self.back_recover_max_steps = 3
        self.back_recover_steps = 0
        self.back_return_mode = False

        self.reacquire_start_time = None
        self.reacquire_return_state = None
        self.last_reacquire_cmd_time = 0.0

        # 到达验收：必须连续多帧满足 Z/X。
        self.arrived_confirm_frames = 3
        self.arrived_ok_count = 0

        # 周期性重发当前希望 target_3d_monitor 跟踪的 ID，避免节点重启后 ID 不同步。
        self.last_target_id_pub_time = 0.0
        self.target_id_pub_interval = 1.0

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

        # 终端/APP 显式确认“投递完成/允许返航”的话题。
        # 到达 ID2 并进入 WAIT_CONFIRM 后，发布：
        #   ros2 topic pub /delivery_done std_msgs/msg/Bool "{data: true}" --once
        # 状态机会进入 DELIVERY_DONE，并在主循环中自动切换到 ID0 返航流程。
        self.delivery_done_sub = self.create_subscription(
            Bool,
            '/delivery_done',
            self.delivery_done_callback,
            10
        )

        # 主循环：10 Hz
        self.timer = self.create_timer(0.1, self.loop)

        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')
        self.get_logger().warn('V15 SEARCH ACTIVE: WAIT_TARGET_VISIBLE uses low-frequency SEARCH pulse.')
        self.get_logger().warn('V15 HOME SEARCH ACTIVE: WAIT_HOME_VISIBLE uses low-frequency SEARCH pulse.')
        self.get_logger().warn('STEP21N ACTIVE: REACQUIRE exits on 2D/observe_only target hit.')
        self.get_logger().warn('STEP21M ACTIVE: WAIT_HOME_VISIBLE callback fast-exit to RETURN_HOME enabled.')
        self.get_logger().warn('STEP21L ACTIVE: REACQUIRE exit resets NAV/RETURN acquisition window.')
        self.get_logger().warn('STEP21K ACTIVE: NAV_TO_TAG holds after FAR_2D/2D sighting; no immediate REACQUIRE.')
        self.get_logger().warn('STEP21J ACTIVE: SEARCH_HOME accepts 2D/observe_only id=0 and enters RETURN_HOME.')
        self.get_logger().warn('V22 ACTIVE: staged X/Z corridor + moving FAR_2D fallback enabled.')
        self.get_logger().info(
            f'params: target3d_timeout={self.target3d_timeout}s, '
            f'arrived_x_limit={self.arrived_x_limit:.2f}m, '
            f'final_align_x_limit={self.final_align_x_limit:.2f}m, '
            f'buffer_x_limit={self.buffer_x_limit:.2f}m, '
            f'approach_x_limit={self.approach_x_limit:.2f}m, '
            f'search_x_limit={self.search_x_limit:.2f}m, '
            f'back_target_z={self.back_target_z_m:.2f}m, '
            f'back_recover_max_steps={self.back_recover_max_steps}, '
            f'arrived_confirm_frames={self.arrived_confirm_frames}'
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

    def tag_lost_too_long(self):
        now = time.time()

        # Step23: if 2D AprilTag detection is still fresh, do not treat bad/missing
        # target_3d as target loss. Far-range target_3d is unreliable when the tag
        # is tiny, so keep the 2D guidance path alive instead of entering REACQUIRE.
        if self.last_detection2d_time is not None:
            if (now - self.last_detection2d_time) <= max(float(self.detection2d_timeout), 3.0):
                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now + 2.0)
                return False

        if self.last_seen_time is None:
            return False
        return (now - self.last_seen_time) > self.lost_timeout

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
        self.last_pulse_cmd = None
        self.waiting_after_pulse = False
        self.post_pulse_start_seq = self.detection_seq
        self.post_pulse_frames = []

        self.arrived_ok_count = 0
        self.back_recover_steps = 0
        self.back_return_mode = False

    # =========================
    # 回调区
    # =========================

    def task_callback(self, msg: Int32):
        # TASK_START_FORCE_TARGET3D_SWITCH
        # 每次收到 /task_target，都强制把视觉 active target 切到本次任务 ID。
        # 解决返航后重新启动 ID2 时，视觉仍停在 ID0，导致 NAV_TO_TAG 但 nav_cmd=STOP 的问题。
        try:
            requested_target_id = int(msg.data)
            self.publish_target3d_target_id(requested_target_id)
            self.get_logger().info(
                f'TASK_START_FORCE_TARGET3D_SWITCH: /target_3d_target_id={requested_target_id}'
            )

            # 新任务开始时清掉 obstacle hold，避免上一阶段状态残留。
            if hasattr(self, 'obstacle_hold_until'):
                self.obstacle_hold_until = 0.0
            if hasattr(self, 'obstacle_hold_active'):
                self.obstacle_hold_active = False
            if hasattr(self, 'last_obstacle_log_time'):
                self.last_obstacle_log_time = 0.0
        except Exception as exc:
            self.get_logger().warn(f'TASK_START_FORCE_TARGET3D_SWITCH failed: {exc}')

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

    def enter_delivery_done(self, source: str):
        """
        在 WAIT_CONFIRM 状态下确认任务点处理完成，允许状态机切换到 ID0 返航。
        这里只负责把状态置为 DELIVERY_DONE；
        真正的 ID0 切换在主循环 State.DELIVERY_DONE 分支中执行。
        """
        if self.state != State.WAIT_CONFIRM:
            self.get_logger().warn(
                f'{source} ignored: current state is {self.state.name}, '
                'not WAIT_CONFIRM.'
            )
            return

        self.state = State.DELIVERY_DONE
        self.reset_pulse_wait()
        self.arrived_ok_count = 0
        self.publish_cmd('STOP')
        self.get_logger().info(f'{source} received. STATE=DELIVERY_DONE')

    def confirm_callback(self, msg: Bool):
        """
        兼容原实体按钮/原终端确认话题 /confirm_btn。
        """
        if msg.data:
            self.enter_delivery_done('/confirm_btn')

    def delivery_done_callback(self, msg: Bool):
        """
        新增终端/APP 明确确认话题 /delivery_done。
        推荐终端命令：
            ros2 topic pub /delivery_done std_msgs/msg/Bool "{data: true}" --once
        """
        if msg.data:
            self.enter_delivery_done('/delivery_done')

    def _detection_id_to_int(self, det):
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
        # 兼容 det.centre / det.center / det.corners 三种字段。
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

            try:
                xs = [float(p.x) for p in det.corners]
                span_x = max(xs) - min(xs) if xs else float('nan')
            except Exception:
                span_x = float('nan')

            if best is None or margin > best_margin:
                best = (det_id, uv[0], uv[1], margin, span_x)
                best_margin = margin

        if best is None:
            return

        det_id, u, v, margin, span_x = best
        self.current_detection2d = {
            'id': int(det_id),
            'u': float(u),
            'v': float(v),
            'decision_margin': float(margin),
            'span_x': float(span_x),
        }
        self.last_detection2d_time = time.time()

        # REACQUIRE_TARGET: 一看到目标，先停车静止采样一段时间。
        # 采样结束后用平均 u/v 继续下面的 Step24 居中判断。
        try:
            if self.state == State.REACQUIRE_TARGET and int(det_id) == int(self.target_id):
                now2 = time.time()

                if not bool(getattr(self, 'reacquire_2d_settled', False)):
                    if not bool(getattr(self, 'reacquire_2d_settle_active', False)):
                        self.reacquire_2d_settle_active = True
                        self.reacquire_2d_stop_until = now2 + float(getattr(self, 'reacquire_2d_stop_settle_sec', 1.30))
                        self.reacquire_2d_sample_count = 0
                        self.reacquire_2d_u_sum = 0.0
                        self.reacquire_2d_v_sum = 0.0
                        self.get_logger().info(
                            f'REACQUIRE_2D_SETTLE start: seen target_id={det_id}, '
                            f'u={float(u):.1f}; STOP and collect stable AprilTag samples.'
                        )

                    self.reacquire_2d_sample_count += 1
                    self.reacquire_2d_u_sum += float(u)
                    self.reacquire_2d_v_sum += float(v)

                    if now2 < float(getattr(self, 'reacquire_2d_stop_until', 0.0)):
                        self.publish_cmd('STOP')
                        self.get_logger().info(
                            f'REACQUIRE_2D_SETTLE collecting: '
                            f'count={self.reacquire_2d_sample_count}, '
                            f'u={float(u):.1f}, stop_left={self.reacquire_2d_stop_until - now2:.2f}s.'
                        )
                        return

                    if self.reacquire_2d_sample_count > 0:
                        u = self.reacquire_2d_u_sum / float(self.reacquire_2d_sample_count)
                        v = self.reacquire_2d_v_sum / float(self.reacquire_2d_sample_count)
                        self.current_detection2d['u'] = float(u)
                        self.current_detection2d['v'] = float(v)

                    self.reacquire_2d_settled = True
                    self.reacquire_2d_settle_active = False
                    self.get_logger().info(
                        f'REACQUIRE_2D_SETTLE done: '
                        f'count={self.reacquire_2d_sample_count}, avg_u={float(u):.1f}.'
                    )
        except Exception:
            pass

        # Minimal closed loop: once a reacquired target has been observed while
        # stopped, leave REACQUIRE without issuing any centering/search command.
        # NAV_TO_TAG will remain stopped until control_usable becomes true.
        if (
            self.state == State.REACQUIRE_TARGET
            and int(det_id) == int(self.target_id)
            and bool(getattr(self, 'reacquire_2d_settled', False))
        ):
            return_state = self.reacquire_return_state or (
                State.RETURN_HOME if int(self.target_id) == int(self.home_id) else State.NAV_TO_TAG
            )
            self.state = return_state
            self.reacquire_start_time = None
            self.reacquire_return_state = None
            self.reset_pulse_wait()
            self.publish_cmd('STOP')
            self.get_logger().info(
                f'REACQUIRE visible and settled; STOP, return to {return_state.name}, '
                'wait for stable control_usable observation.'
            )
            return

        # Step22: remember last 2D target side for reacquire scan direction.
        if float(u) >= self.far_2d_center_x_px:
            self.reacquire_cmd = "SEARCH_LEFT"
        else:
            self.reacquire_cmd = "SEARCH_RIGHT"

        # Step24: REACQUIRE_TARGET must not hand off to NAV_TO_TAG while the tag
        # is still near the image edge. Edge/tiny detections produce unreliable
        # target_3d and cause STOP/SEARCH oscillation. Keep micro-searching until
        # 2D is roughly centered first.
        try:
            if self.state == State.REACQUIRE_TARGET and int(det_id) == int(self.target_id):
                edge_err_px = float(u) - float(self.far_2d_center_x_px)
                edge_gate_px = float(getattr(self, 'reacquire_center_gate_px', 80.0))

                if int(self.target_id) != int(self.home_id) and abs(edge_err_px) > edge_gate_px:
                    now2 = time.time()
                    cmd = "MICRO_LEFT" if edge_err_px > 0.0 else "MICRO_RIGHT"

                    # 关键：把 REACQUIRE 从 SEARCH 锁到 2D 居中模式。
                    # 否则 callback 发完一次 MICRO 后，handle_reacquire_target 又会继续 SEARCH。
                    self.reacquire_cmd = cmd
                    self.reacquire_cmd_interval = float(getattr(self, 'reacquire_center_cmd_interval', 0.45))
                    self.reacquire_center_until = max(
                        float(getattr(self, 'reacquire_center_until', 0.0)),
                        now2 + float(getattr(self, 'reacquire_center_hold_sec', 2.80))
                    )
                    self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.0)
                    self.last_reacquire_cmd_time = now2

                    self.publish_cmd('STOP')
                    self.get_logger().info(
                        f'STEP24: REACQUIRE_TARGET sees edge target_id={det_id}; '
                        f'LOCK CENTER_2D proposed={cmd}, actual=STOP, u={float(u):.1f}, '
                        f'err={edge_err_px:.1f}px, gate={edge_gate_px:.1f}px.'
                    )
                    return

                if int(self.target_id) == int(self.home_id):
                    return_state = State.RETURN_HOME
                    self.return_start_time = time.time()
                    self.has_seen_home_once = True
                    self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
                else:
                    return_state = State.NAV_TO_TAG
                    self.nav_start_time = time.time()
                    self.has_seen_target_once = False
                    self.target_seen_count = 0

                now2 = time.time()
                self.state = return_state
                self.reset_pulse_wait()
                self.waiting_after_pulse = False
                self.arrived_ok_count = 0
                self.reacquire_start_time = None
                self.reacquire_return_state = None
                self.last_reacquire_cmd_time = 0.0
                self.last_wait_log_time = 0.0
                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)
                self.last_far_2d_cmd_time = 0.0
                self.reacquire_hit_stop_until = now2 + 0.30
                self.publish_cmd('STOP')
                self.get_logger().info(
                    f'STEP21N: REACQUIRE_TARGET detections2d hit target_id={det_id}. '
                    f'STOP and return to {self.state.name}; u={float(u):.1f}, v={float(v):.1f}.'
                )
                return
        except Exception:
            pass



        # Step21M：/detections 二维检测也可直接抢占 SEARCH_HOME。
        # 如果二维检测短暂扫到 home id=0，立即进入 RETURN_HOME，避免错过这一帧。
        try:
            if self.state == State.SEARCH_HOME and int(det_id) == int(self.home_id):
                self.publish_cmd('STOP')
                self.has_seen_home_once = True
                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.reacquire_hit_stop_until = time.time() + 0.35
                self.state = State.RETURN_HOME
                self.get_logger().info(
                    f'STEP21M: SEARCH_HOME detections2d_callback hit home id=0. '
                    f'STATE=RETURN_HOME immediately. u={float(u):.1f}, v={float(v):.1f}.'
                )
                return
        except Exception:
            pass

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

    def estimate_z_from_span(self, span_x: float):
        if not math.isfinite(span_x) or span_x <= 1e-6:
            return float('nan')
        return self.span_distance_scale_m_px / span_x + self.span_distance_offset_m

    def body_u_reference(self, z_est: float):
        if not math.isfinite(z_est) or z_est <= 0.05:
            return self.far_2d_center_x_px
        return self.body_u_constant_px + self.body_u_inverse_z_px_m / z_est

    def corridor_forward_limit_by_z(self, z: float):
        """
        Z 分段横向容忍走廊。

        返回：
            x_limit_m, phase_label, forward_cmd

        这个函数只定义“允许继续前进”的横向阈值，不定义最终到达阈值。
        最终到达仍由 arrived_xy_ok / wait_confirm_x_limit 控制。
        """
        if not math.isfinite(z):
            return None, 'Z_INVALID', 'STOP'

        if z > 3.0:
            return 0.50, 'Z_GT_3M_X_0P50', 'FORWARD_STEP'
        if z > 2.0:
            return 0.40, 'Z_2P0_TO_3P0M_X_0P40', 'FORWARD_STEP'
        if z > 1.6:
            return 0.30, 'Z_1P6_TO_2P0M_X_0P30', 'FORWARD_STEP'
        if z > 1.2:
            return 0.25, 'Z_1P2_TO_1P6M_X_0P25', 'FORWARD_SLOW'
        if z > 1.0:
            return 0.20, 'Z_1P0_TO_1P2M_X_0P20', 'FORWARD_SLOW'
        if z > 0.55:
            return 0.15, 'Z_0P55_TO_1P0M_X_0P15', 'FORWARD_SLOW'
        if z > 0.40:
            return self.final_align_forward_x_limit, 'Z_0P40_TO_0P55M_X_0P08', 'MICRO_FORWARD'

        return self.arrived_x_limit, 'Z_LE_0P40_ARRIVAL_ONLY', 'STOP'

    def u_deadband_for_z(self, z_est: float):
        """
        2D fallback 的像素横向容忍阈值。

        不再使用固定 20px 中心死区；而是把当前 Z 阶段允许的横向
        x_limit_m 投影成像素：u_limit = fx * x_limit_m / z。
        """
        if not math.isfinite(z_est) or z_est <= 0.05:
            return 60.0

        x_limit_m, _, _ = self.corridor_forward_limit_by_z(z_est)
        if x_limit_m is None:
            return 60.0

        fx = float(getattr(self, 'fx_for_2d_px', 690.9))
        return max(20.0, min(160.0, fx * float(x_limit_m) / float(z_est)))

    def lateral_cmd_by_u_error(self, err_px: float):
        return self.cmd_u_decrease if err_px > 0.0 else self.cmd_u_increase

    def decide_far_2d_cmd(self):
        """
        远距离 3D 不可用时的 2D 粗导航。

        输入：
            AprilTag 2D 检测的 u / span_x。
        估计：
            z_by_span = scale / span_x + offset
            u_ref     = 625.01 + 20.49 / z_by_span
            u_error   = u - u_ref
        决策：
            用 z_by_span 所在距离阶段的 x_limit_m 换算像素阈值。

        注意：2D fallback 不能做近距离到达确认，z_by_span <= 1.2m 时只 STOP 等 3D。
        """
        d = self.current_detection2d or {}
        u = float(d.get('u', self.far_2d_center_x_px))
        span_x = float(d.get('span_x', float('nan')))
        z_est = self.estimate_z_from_span(span_x)
        u_ref = self.body_u_reference(z_est)
        err_px = u - u_ref

        if (not math.isfinite(z_est)) or z_est <= 0.0:
            return 'STOP', err_px, 'FAR_2D_Z_EST_INVALID_STOP', z_est, float('nan')

        min_z = float(getattr(self, 'far_2d_min_forward_z_m', 1.20))
        max_z = float(getattr(self, 'far_2d_max_forward_z_m', 5.00))

        if z_est <= min_z:
            return 'STOP', err_px, 'FAR_2D_DISABLED_NEAR_RANGE_WAIT_3D', z_est, float('nan')

        if z_est > max_z:
            # 极小 span_x 下 z_by_span 误差会被放大。太远只停车等待更清晰观测。
            return 'STOP', err_px, 'FAR_2D_TOO_FAR_OR_TINY_TAG_STOP', z_est, float('nan')

        x_limit_m, z_label, forward_cmd = self.corridor_forward_limit_by_z(z_est)
        if x_limit_m is None:
            return 'STOP', err_px, 'FAR_2D_NO_CORRIDOR_STOP', z_est, float('nan')

        fx = float(getattr(self, 'fx_for_2d_px', 690.9))
        u_limit_px = max(20.0, min(160.0, fx * float(x_limit_m) / float(z_est)))

        if abs(err_px) <= u_limit_px:
            return forward_cmd, err_px, f'FAR_2D_CORRIDOR_FORWARD_{z_label}', z_est, u_limit_px

        cmd = self.lateral_cmd_by_u_error(err_px)
        return cmd, err_px, f'FAR_2D_CORRIDOR_LATERAL_{z_label}', z_est, u_limit_px

    def handle_far_2d_guidance(self, return_state: State, allow_with_target3d: bool = False):
        """
        2D fallback 粗导航。

        触发条件：
          - /target_3d 不新鲜；或
          - allow_with_target3d=True 且当前 3D 为 DEPTH_INVALID / OUT_OF_RANGE。

        安全边界：
          - 只在 z_by_span > far_2d_min_forward_z_m 时允许移动；
          - 近距离不使用 2D 前进；
          - 2D fallback 每 far_2d_cmd_interval 秒最多发一拍动作；
          - 两拍之间持续 STOP，避免连续盲动。
        """
        # allow_with_target3d=False: 仅在 /target_3d 不新鲜时启用。
        # allow_with_target3d=True: /target_3d 新鲜但 OUT_OF_RANGE / DEPTH_INVALID 时也允许 2D 接管。
        if (not allow_with_target3d) and self.target3d_fresh():
            return False

        if not self.detection2d_fresh():
            return False

        now = time.time()
        proposed_cmd, err_px, phase, z_est, u_limit_px = self.decide_far_2d_cmd()

        # 先默认停车；只有到达命令冷却周期才打一拍 2D 粗导航。
        if proposed_cmd == 'STOP':
            self.publish_cmd('STOP')
            if now - self.last_far_2d_cmd_time >= self.far_2d_cmd_interval:
                self.last_far_2d_cmd_time = now
                self.get_logger().info(
                    f'{phase}: id={self.target_id}, z_by_span={z_est:.3f}m, '
                    f'u_error={err_px:.1f}px. STOP; wait for stable 3D.'
                )
            return True

        if now - self.last_far_2d_cmd_time < self.far_2d_cmd_interval:
            self.publish_cmd('STOP')
            return True

        # 2D fallback movement must use the same pulse/settle gate as 3D motion.
        # Direct publish_cmd() causes repeated blind pulses before vision feedback updates.
        if not self.publish_pulse_cmd(proposed_cmd):
            self.publish_cmd('STOP')
            return True

        self.last_far_2d_cmd_time = now
        self.far_2d_hold_until = max(
            float(getattr(self, 'far_2d_hold_until', 0.0)),
            now + max(
                float(getattr(self, 'post_pulse_settle_time', 3.2)),
                float(getattr(self, 'far_2d_cmd_interval', 3.5))
            )
        )
        self.get_logger().info(
            f'{phase}: cmd={proposed_cmd}, id={self.target_id}, '
            f'z_by_span={z_est:.3f}m, u_error={err_px:.1f}px, '
            f'u_limit={u_limit_px:.1f}px. 2D fallback pulse issued through pulse gate.'
        )
        return True

    def target_docking_wait_ready(self):
        """
        判断当前是否已经满足“目标对接完成 / 可进入 WAIT_CONFIRM”。

        与旧 arrived 逻辑不同：
          - 距离只设上限，不设下限；
          - Z 太小表示已经足够近，不再判成 TOO_CLOSE_BACKWARD_REQUIRED；
          - X 使用 wait_confirm_x_limit，V2.2 默认为 0.05m，避免近距离横向误差过大时误确认。
        """
        if self.state != State.NAV_TO_TAG:
            return False
        if not self.target3d_fresh():
            return False
        if self.current_target3d is None:
            return False

        t = self.current_target3d
        if not t.get('valid', False):
            return False
        if int(t.get('id', -999)) != int(self.target_id):
            return False

        try:
            x = float(t.get('x', float('nan')))
            z = float(t.get('z', float('nan')))
        except Exception:
            return False

        if not math.isfinite(x) or not math.isfinite(z):
            return False

        return (z <= self.wait_confirm_z_upper_m) and (abs(x) <= self.wait_confirm_x_limit)

    def obstacle_callback(self, msg: String):
        """
        接收视觉层发布的 /obstacle_state。

        第四步：加入 obstacle hold 粘滞停车。
        只要检测到一次 STOP，就至少保持 obstacle_hold_duration 秒 STOP。
        这样可以抵抗深度 ROI 抖动和 topic 瞬时波动。
        """
        if not getattr(self, 'enable_obstacle_guard', False):
            self.current_obstacle_state = None
            self.last_obstacle_time = None
            self.obstacle_hold_until = 0.0
            self.obstacle_hold_active = False
            self.obstacle_clear_stable_count = 0
            return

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

        if has_obstacle and level == 'STOP':
            # 关键：STOP 触发后保持一段时间，防止状态机在检测抖动间隙继续发前进/转向。
            self.obstacle_hold_until = max(
                self.obstacle_hold_until,
                now + self.obstacle_hold_duration
            )
            self.obstacle_hold_active = True
            self.obstacle_clear_stable_count = 0

        elif level == 'CLEAR' and not has_obstacle:
            self.obstacle_clear_stable_count += 1
        else:
            self.obstacle_clear_stable_count = 0

    def obstacle_state_fresh(self):
        if not getattr(self, 'enable_obstacle_guard', False):
            return False
        if self.current_obstacle_state is None:
            return False
        if self.last_obstacle_time is None:
            return False
        return (time.time() - self.last_obstacle_time) <= self.obstacle_state_timeout

    def obstacle_stop_active(self):
        """
        第四步逻辑：
          1. 当前新鲜 /obstacle_state 是 STOP：立即 active，并刷新 hold；
          2. 即使当前 STOP 短暂消失，只要还在 hold 窗口内，也继续 active；
          3. hold 超时后自动释放。

        当前只响应 STOP，不响应 WARN。
        WARN 前进拦截已由第三步底盘层负责。
        """
        if not getattr(self, 'enable_obstacle_guard', False):
            self.obstacle_hold_until = 0.0
            self.obstacle_hold_active = False
            return False

        now = time.time()

        # 粘滞停车窗口：优先级最高。
        if now < self.obstacle_hold_until:
            self.obstacle_hold_active = True
            return True

        self.obstacle_hold_active = False

        if not self.obstacle_state_fresh():
            return False

        obs = self.current_obstacle_state or {}
        if obs.get('ok', True) is False:
            return False

        level = str(obs.get('level', 'UNKNOWN')).upper()
        has_obstacle = bool(obs.get('has_obstacle', False))

        if has_obstacle and level == 'STOP':
            self.obstacle_hold_until = max(
                self.obstacle_hold_until,
                now + self.obstacle_hold_duration
            )
            self.obstacle_hold_active = True
            return True

        return False

    def obstacle_guard_motion_state(self):
        """
        只在运动相关状态下启用障碍物 STOP/HOLD。
        """
        if not getattr(self, 'enable_obstacle_guard', False):
            return False

        return self.state in [
            State.NAV_TO_TAG,
            State.RETURN_HOME,
            State.BACK_TO_FINAL_ALIGN,
            State.REACQUIRE_TARGET,
        ]

    def handle_obstacle_stop_only(self, context: str = ''):
        """
        状态机层全局 STOP/HOLD 保护。

        第四步：一旦进入 obstacle hold，状态机本层不再继续发布
        FORWARD_STEP / MICRO_LEFT / MICRO_RIGHT / SEARCH 等导航动作。
        """
        if not getattr(self, 'enable_obstacle_guard', False):
            return False

        # 如果当前目标数据已经过期，或 target_3d.id 与任务目标不一致，
        # 不让 obstacle hold 抢占。此时应允许状态机进入搜索/重捕获逻辑。
        try:
            if (not self.target3d_fresh()) or (
                self.current_target3d is not None and
                int(self.current_target3d.get('id', -999)) != int(self.target_id)
            ):
                return False
        except Exception:
            pass

        # 返航搜索 ID0 时必须允许原地旋转搜索，不能被 obstacle hold 卡住。
        if self.state == State.SEARCH_HOME:
            return False

        # 第九步：如果已经满足目标对接完成条件，不让 obstacle hold 抢占。
        # 否则会出现 target 已经 Z 很近，但状态机一直停在 NAV_TO_TAG，无法进入 WAIT_CONFIRM。
        if self.target_docking_wait_ready():
            self.get_logger().info(
                'Skip obstacle hold: target docking wait-ready, let NAV logic enter WAIT_CONFIRM.'
            )
            return False

        if not self.obstacle_stop_active():
            return False

        self.publish_cmd('STOP')
        self.arrived_ok_count = 0
        self.waiting_after_pulse = False

        now = time.time()
        if now - self.last_obstacle_log_time >= 0.5:
            obs = self.current_obstacle_state or {}
            hold_left = max(0.0, self.obstacle_hold_until - now)
            self.get_logger().warn(
                f'OBSTACLE HOLD {context}: '
                f'level={obs.get("level", None)}, '
                f'C={obs.get("center_near_m", None)}m, '
                f'L={obs.get("left_near_m", None)}m, '
                f'R={obs.get("right_near_m", None)}m, '
                f'free_side={obs.get("free_side", "UNKNOWN")}, '
                f'hold_left={hold_left:.2f}s. '
                f'Publish /nav_cmd=STOP. No navigation command during hold.'
            )
            self.last_obstacle_log_time = now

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


        # Step21J：/target_3d observe_only 也可作为二维视觉观测。
        # 关键点：这里必须放在 valid/depth 检查之前。
        # 因为远距离或深度无效时，x/z 可能不可用，但 u/v 仍然能说明 AprilTag 已被二维相机看到。
        now = time.time()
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


        # Step21M：SEARCH_HOME 中一旦 /target_3d observe_only 看到 home id=0，
        # 立即切入 RETURN_HOME，不再等下一轮 loop 的 detection2d_fresh。
        # 这是为了解决“短暂扫到 ID0，但下一轮 loop 前已经转走，导致仍然 SEARCH_HOME”的偶发现象。
        try:
            if self.state == State.SEARCH_HOME and int(tag_id) == int(self.home_id):
                self.publish_cmd('STOP')
                self.has_seen_home_once = True
                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.reacquire_hit_stop_until = time.time() + 0.35
                self.state = State.RETURN_HOME
                self.get_logger().info(
                    'STEP21M: SEARCH_HOME target3d_callback observe_only hit home id=0. '
                    'STATE=RETURN_HOME immediately.'
                )
                return
        except Exception:
            pass


        # Step21N：REACQUIRE_TARGET 中只要 observe_only 看到当前目标 ID，
        # 即使 3D 深度无效，也立即退出原地搜索，切回 NAV/RETURN，由 FAR_2D 接管。
        # 这用于消除“已经识别到 ID2/ID0，但还多原地转一圈”的偶发现象。
                # Step25: do not let observe_only /target_3d leave REACQUIRE_TARGET.
        # Edge/tiny targets are allowed to guide 2D centering only; handing them
        # to NAV_TO_TAG re-enables false 3D STOP/SEARCH oscillation.
        if self.state == State.REACQUIRE_TARGET:
            return

        control_usable = bool(data.get('control_usable', False))
        if not control_usable:
            # Observation remains available through current_detection2d, but a
            # rejected/raw frame must never refresh target3d_fresh or move base.
            return

        # Step12: 即使 3D depth 无效，只要 AprilTag 2D 已进入 close docking visual gate，
        # 也要接收这帧，避免把“近距离可见但深度不稳”误判为目标丢失。
        docking_visual_state = str(data.get('docking_visual_state', 'NORMAL_TRACKING'))
        docking_visual_visible = docking_visual_state.startswith('DOCKING_CLOSE')

        valid = bool(data.get('valid', False)) and control_usable
        if (not valid) and (not docking_visual_visible):
            return

        try:
            x = float(data.get('stable_x_body', data.get('x_body', float('nan'))))
            z = float(data.get('stable_z', data.get('z', float('nan'))))
        except Exception:
            return

        if (not math.isfinite(x) or not math.isfinite(z)) and (not docking_visual_visible):
            return

        t = {
            'id': tag_id,
            'x': x,
            'x_body': x,
            'x_camera': float(data.get('x_camera', data.get('x', float('nan')))),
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
            'u': float(data.get('stable_u', data.get('u', float('nan')))),
            'v': float(data.get('v', float('nan'))),
            'span_x': float(data.get('span_x', float('nan'))),
            'control_usable': True,
            'control_reason': str(data.get('control_reason', 'stable')),
            'u_reference': float(data.get('u_reference', float('nan'))),
            'u_error_body': float(data.get('u_error_body', float('nan'))),
            # Step12: 近距离 AprilTag 视觉门控字段。
            'docking_visual_state': docking_visual_state,
            'docking_visual_visible': bool(docking_visual_visible),
            'docking_visual_center_ok': bool(data.get('docking_visual_center_ok', False)),
            'docking_visual_confirm_ready': bool(data.get('docking_visual_confirm_ready', False)),
            'docking_visual_u_error_px': float(data.get('docking_visual_u_error_px', float('nan'))),
            'stamp': float(data.get('stamp', time.time())),
        }

        # All control classifications must be derived from the same stable X/Z
        # values. Do not mix the six-frame median with fields from the raw frame.
        t = self.refresh_target3d_decision_fields(t)

        now = time.time()
        self.current_target3d = t

        # Step15: 搜索态中一旦 callback 收到当前目标，立即抢占退出 REACQUIRE_TARGET。
        if self.force_exit_reacquire_on_target_hit(t, source='target3d_callback'):
            return
        self.last_seen_time = now
        self.last_detection_time = now
        self.detection_seq += 1

        if self.waiting_after_pulse:
            if now - self.last_pulse_cmd_time >= self.post_pulse_settle_time:
                if self.detection_seq > self.post_pulse_start_seq:
                    self.post_pulse_frames.append(t.copy())
                    if len(self.post_pulse_frames) > 8:
                        self.post_pulse_frames = self.post_pulse_frames[-8:]

        if self.state == State.NAV_TO_TAG:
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
    # 短动作控制
    # =========================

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
            return_state = self.state
            if return_state == State.REACQUIRE_TARGET:
                return_state = self.reacquire_return_state or State.NAV_TO_TAG
            self.start_reacquire(return_state, '/target_3d lost after pulse motion')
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

    def refresh_target3d_decision_fields(self, t: dict):
        x = float(t['x'])
        z = float(t['z'])
        ax = abs(x)

        stage = self.stage_by_z(z)
        t['distance_stage_by_z'] = stage
        t['abs_x_m'] = ax
        if not math.isfinite(x):
            t['lateral_stage_by_x'] = 'UNKNOWN'
        elif x > self.arrived_x_limit:
            t['lateral_stage_by_x'] = 'RIGHT'
        elif x < -self.arrived_x_limit:
            t['lateral_stage_by_x'] = 'LEFT'
        else:
            t['lateral_stage_by_x'] = 'CENTER'

        # 第九步：WAIT_CONFIRM 的距离判据只保留上限。
        # 只要 Z <= wait_confirm_z_upper_m 且横向误差在 wait_confirm_x_limit 内，
        # 就认为可以进入 WAIT_CONFIRM；Z 过小不再要求倒车回 FINAL_ALIGN。
        wait_z_ok = (math.isfinite(z) and z <= self.wait_confirm_z_upper_m)
        wait_x_ok = (ax <= self.wait_confirm_x_limit)

        t['arrived_xy_ok'] = bool(wait_z_ok and wait_x_ok)
        t['need_back_to_final_align'] = False

        if t['arrived_xy_ok']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_LATERAL_OK_UPPER_ONLY'
        elif stage == 'TOO_CLOSE':
            t['lateral_control_zone_by_xz'] = 'TOO_CLOSE_BUT_NOT_X_ALIGNED'
        elif t['need_back_to_final_align']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_Z_BUT_LATERAL_NOT_ALIGNED'
        elif stage == 'FINAL_ALIGN':
            if ax <= self.arrived_x_limit:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_READY_TO_FORWARD'
            elif ax <= self.final_align_x_limit:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_CORRECT_LATERAL'
            else:
                t['lateral_control_zone_by_xz'] = 'FINAL_ALIGN_LATERAL_TOO_LARGE'
        elif stage == 'BUFFER':
            if ax <= self.arrived_x_limit:
                t['lateral_control_zone_by_xz'] = 'BUFFER_CENTER'
            elif ax <= self.buffer_x_limit:
                t['lateral_control_zone_by_xz'] = 'BUFFER_CORRECT_LATERAL'
            elif ax <= self.approach_x_limit:
                t['lateral_control_zone_by_xz'] = 'BUFFER_LATERAL_LARGE_CORRECT_FIRST'
            else:
                t['lateral_control_zone_by_xz'] = 'BUFFER_LATERAL_TOO_LARGE'
        elif stage == 'APPROACH':
            if ax <= self.approach_x_limit:
                t['lateral_control_zone_by_xz'] = 'APPROACH_WORK_ZONE'
            elif ax <= self.search_x_limit:
                t['lateral_control_zone_by_xz'] = 'APPROACH_SEARCH_ZONE'
            else:
                t['lateral_control_zone_by_xz'] = 'APPROACH_LATERAL_OUTSIDE'
        else:
            t['lateral_control_zone_by_xz'] = 'UNKNOWN'

        return t

    def lateral_cmd_by_x(self, x: float):
        """
        根据车体系横向误差选择横向微调命令。

        当前坐标约定来自 /target_3d:
            x > 0：目标在真实车体右侧；
            x < 0：目标在真实车体左侧。

        实车验证结果：
            MICRO_RIGHT 可使 x>0 的右偏误差向 0 收敛；
            因此 RIGHT -> MICRO_RIGHT，LEFT -> MICRO_LEFT。
        """
        if x > 0:
            return 'MICRO_RIGHT'
        return 'MICRO_LEFT'

    def decide_nav_cmd_by_target3d(self, t: dict):
        """
        根据 /target_3d 的 X/Z 决定底盘命令。

        返回：
            cmd, phase, arrived, need_back, bad_alignment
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

        if t.get('need_back_to_final_align', False):
            return 'MICRO_BACKWARD', 'BACK_TO_FINAL_ALIGN', False, True, False

        if t.get('arrived_xy_ok', False):
            return 'STOP', 'ARRIVED_CANDIDATE', True, False, False

        if stage == 'TOO_CLOSE':
            # 第九步：过近但尚未满足 X 对齐时，先 STOP，不再强制倒车。
            # 如果满足 arrived_xy_ok，上面已经提前返回 ARRIVED_CANDIDATE。
            return 'STOP', 'TOO_CLOSE_STOP_NOT_WAIT_READY', False, False, True

        if stage in ['DEPTH_INVALID', 'OUT_OF_RANGE']:
            return 'STOP', stage, False, False, True

        if stage == 'FINAL_ALIGN':
            x_limit, z_label, forward_cmd = self.corridor_forward_limit_by_z(z)
            if ax <= x_limit:
                return forward_cmd, f'FINAL_ALIGN_FORWARD_{z_label}', False, False, False
            if ax <= self.final_align_hard_x_limit:
                return self.lateral_cmd_by_x(x), f'FINAL_ALIGN_CORRECT_LATERAL_{z_label}', False, False, False
            return 'STOP', 'FINAL_ALIGN_BAD_X', False, False, True

        if stage == 'BUFFER':
            x_limit, z_label, forward_cmd = self.corridor_forward_limit_by_z(z)
            if ax <= x_limit:
                return forward_cmd, f'BUFFER_FORWARD_{z_label}', False, False, False
            if ax <= self.approach_x_limit:
                return self.lateral_cmd_by_x(x), f'BUFFER_CORRECT_LATERAL_{z_label}', False, False, False
            return 'STOP', 'BUFFER_BAD_X', False, False, True

        if stage == 'APPROACH':
            x_limit, z_label, forward_cmd = self.corridor_forward_limit_by_z(z)
            if ax <= x_limit:
                return forward_cmd, f'APPROACH_FORWARD_{z_label}', False, False, False
            if ax <= self.approach_x_limit:
                return self.lateral_cmd_by_x(x), f'APPROACH_CORRECT_LATERAL_{z_label}', False, False, False
            if ax <= self.search_x_limit:
                return self.lateral_cmd_by_x(x), f'APPROACH_SEARCH_X_{z_label}', False, False, False
            return 'STOP', f'APPROACH_BAD_X_{z_label}_NO_AUTO_SEARCH', False, False, True

        return 'STOP', 'UNKNOWN', False, False, True

    # =========================
    # 导航处理
    # =========================

    def start_reacquire(self, return_state: State, reason: str):
        """
        当前目标短时丢失后进入重捕获状态。

        return_state 表示重新看到当前 target_id 后要回到哪个状态：
            NAV_TO_TAG / RETURN_HOME / BACK_TO_FINAL_ALIGN
        """
        if return_state == State.REACQUIRE_TARGET:
            return_state = self.reacquire_return_state or State.NAV_TO_TAG

        self.publish_cmd('STOP')
        self.reset_pulse_wait()
        self.arrived_ok_count = 0
        self.reacquire_return_state = return_state
        self.reacquire_start_time = time.time()
        self.last_reacquire_cmd_time = 0.0
        self.reacquire_cmd_interval = float(getattr(self, 'search_cmd_interval', 1.60))
        self.reacquire_center_until = 0.0
        self.reacquire_2d_settle_active = False
        self.reacquire_2d_settled = False
        self.reacquire_2d_stop_until = 0.0
        self.reacquire_2d_sample_count = 0
        self.reacquire_2d_u_sum = 0.0
        self.reacquire_2d_v_sum = 0.0
        self.current_target3d = None
        self.last_seen_time = None
        self.state = State.REACQUIRE_TARGET

        self.get_logger().warn(
            f'{reason}. STATE=REACQUIRE_TARGET. '
            f'target_id={self.target_id}, return_state={return_state.name}, '
            f'timeout={self.reacquire_timeout:.1f}s'
        )

    def handle_reacquire_target(self):
        """
        停车等待当前 target_id 重新进入视野。
        重新捕获并完成稳定采样后，回到丢失前的导航状态。
        """
        self.publish_target3d_target_id(force=False)

        now = time.time()
        if self.reacquire_start_time is None:
            self.reacquire_start_time = now

        if bool(getattr(self, 'reacquire_2d_settle_active', False)):
            stop_until = float(getattr(self, 'reacquire_2d_stop_until', 0.0))
            if now < stop_until:
                self.publish_cmd('STOP')
                return

        # REACQUIRE 中只有足够大的 /target_3d 才允许退出搜索。
        # 小码 span_x 过小时，X/Z 假值太多，只能交给 2D 居中。
        reacquire_t3d_usable = False
        if self.target3d_fresh():
            try:
                t0 = self.current_target3d or {}
                tid0 = int(t0.get('id', -999))
                valid0 = bool(t0.get('valid', False))
                span0 = float(t0.get('span_x', float('nan')))
                if tid0 == int(self.target_id) and valid0:
                    if int(self.target_id) == int(self.home_id):
                        reacquire_t3d_usable = True
                    elif math.isfinite(span0) and span0 >= float(getattr(self, 'target3d_reacquire_min_span_px', 35.0)):
                        reacquire_t3d_usable = True
            except Exception:
                reacquire_t3d_usable = False

        if reacquire_t3d_usable:
            self.publish_cmd('STOP')
            return_state = self.reacquire_return_state or (
                State.RETURN_HOME if self.target_id == self.home_id else State.NAV_TO_TAG
            )

            if self.target_id == self.home_id:
                self.has_seen_home_once = True
                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
            else:
                self.has_seen_target_once = True
                self.target_seen_count = max(self.target_seen_count, self.min_seen_count)

            # Step21L：普通轮询退出 REACQUIRE 时也重置导航获取窗口，保持和 callback 快速退出一致。
            now2 = time.time()
            if return_state == State.NAV_TO_TAG:
                self.nav_start_time = now2
                self.last_seen_time = now2
                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)
                self.last_far_2d_cmd_time = 0.0
            elif return_state == State.RETURN_HOME:
                self.return_start_time = now2
                self.last_seen_time = now2
                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)
                self.last_far_2d_cmd_time = 0.0

            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.reacquire_start_time = None
            self.reacquire_return_state = None
            self.last_wait_log_time = 0.0
            self.state = return_state

            t = self.current_target3d
            self.get_logger().info(
                f'REACQUIRE_TARGET success. id={t["id"]}, '
                f'X={t["x"]:.3f}m, Z={t["z"]:.3f}m. '
                f'Return to {self.state.name}.'
            )
            return

        # Any visible target keeps the base stopped. The detections callback
        # exits REACQUIRE only after its settle window.
        if int(self.target_id) != int(self.home_id) and self.detection2d_fresh():
            self.publish_cmd('STOP')
            return

        elapsed = now - self.reacquire_start_time
        if elapsed > self.reacquire_timeout:
            self.publish_cmd('STOP')
            self.state = State.SAFE_STOP
            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.reacquire_start_time = None
            self.reacquire_return_state = None
            self.get_logger().warn(
                f'REACQUIRE_TARGET timeout (>{self.reacquire_timeout:.1f}s). '
                f'target_id={self.target_id} not found. STATE=SAFE_STOP'
            )
            return

        # V15 SEARCH:
        # Low-frequency pulse search for current target_id.
        # Do not use publish_pulse_cmd here, because target may be invisible.
        interval = float(getattr(self, 'reacquire_cmd_interval', getattr(self, 'search_cmd_interval', 1.60)))
        cmd = str(getattr(self, 'reacquire_cmd', 'SEARCH_LEFT'))

        if now - self.last_reacquire_cmd_time >= interval:
            self.last_reacquire_cmd_time = now
            if cmd not in ['SEARCH_LEFT', 'SEARCH_RIGHT']:
                cmd = 'SEARCH_LEFT'

            self.publish_cmd(cmd)
            self.get_logger().info(
                f'[V15_REACQUIRE_SEARCH] publish cmd={cmd}, '
                f'target_id={self.target_id}, elapsed={elapsed:.1f}s, '
                f'interval={interval:.2f}s.'
            )
        else:
            self.publish_cmd('STOP')

        return

    def handle_close_docking_visual_gate(self, is_return: bool = False):
        """
        Step12: 近距离 AprilTag 视觉门控。

        只在 NAV_TO_TAG 生效，不影响 RETURN_HOME / SEARCH_HOME。

        规则：
          - DOCKING_CLOSE_CENTER_OK:
                认为近距离目标已经可见且居中，连续确认后进入 WAIT_CONFIRM。
          - DOCKING_CLOSE_OFFCENTER_LEFT/RIGHT:
                只 STOP，不进 REACQUIRE，不后退，不原地乱修。
          - DOCKING_CLOSE_CENTER_NOT_READY:
                如果 3D 仍 valid，则交给原 X/Z 导航；
                如果 3D invalid，则 STOP 等待稳定。
        """
        if is_return:
            return False
        if self.state != State.NAV_TO_TAG:
            return False
        if not self.target3d_fresh():
            return False
        if self.current_target3d is None:
            return False

        t = self.current_target3d

        # V13D FIX:
        # 3D X/Z arrival has higher priority than docking_visual offcenter.
        # If x/z already satisfy arrival-confirm gate, do not issue MICRO_LEFT/RIGHT
        # from image-space u_error. This prevents repeated MICRO_RIGHT at
        # z≈0.35, x_body≈0.04.
        try:
            x_arr = float(t.get('x_body', t.get('x', float('nan'))))
            z_arr = float(t.get('z', float('nan')))
        except Exception:
            x_arr = float('nan')
            z_arr = float('nan')

        zone_arr = str(t.get('lateral_control_zone_by_xz', ''))
        arrived_by_xz = (
            math.isfinite(x_arr)
            and math.isfinite(z_arr)
            and z_arr <= self.wait_confirm_z_upper_m
            and abs(x_arr) <= self.wait_confirm_x_limit
        )

        if arrived_by_xz or zone_arr.startswith('ARRIVED_LATERAL_OK'):
            self.arrived_ok_count += 1
            self.publish_cmd('STOP')
            self.waiting_after_pulse = False

            self.get_logger().info(
                f'ARRIVED_XZ_GATE before docking visual: '
                f'x_body={x_arr:.3f}m, z={z_arr:.3f}m, '
                f'zone={zone_arr}, '
                f'arrived_count={self.arrived_ok_count}/{self.arrived_confirm_frames}.'
            )

            if self.arrived_ok_count >= self.arrived_confirm_frames:
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.get_logger().info('ARRIVED_XZ_GATE -> STATE=WAIT_CONFIRM')

            return True

        dvs = str(t.get('docking_visual_state', 'NORMAL_TRACKING'))

        if not dvs.startswith('DOCKING_CLOSE'):
            return False

        u_err = float(t.get('docking_visual_u_error_px', float('nan')))
        confirm_ready = bool(t.get('docking_visual_confirm_ready', False))
        center_ok = bool(t.get('docking_visual_center_ok', False))

        if dvs == 'DOCKING_CLOSE_CENTER_OK' and confirm_ready and center_ok:
            self.arrived_ok_count += 1
            self.publish_cmd('STOP')
            self.waiting_after_pulse = False

            self.get_logger().info(
                f'DOCKING_VISUAL_GATE center-ok: '
                f'u_error={u_err:.1f}px, '
                f'arrived_count={self.arrived_ok_count}/{self.arrived_confirm_frames}. '
                f'Preparing WAIT_CONFIRM.'
            )

            if self.arrived_ok_count >= self.arrived_confirm_frames:
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.get_logger().info(
                    'DOCKING_VISUAL_GATE -> STATE=WAIT_CONFIRM'
                )
            return True

        if dvs in ['DOCKING_CLOSE_OFFCENTER_LEFT', 'DOCKING_CLOSE_OFFCENTER_RIGHT']:
            self.arrived_ok_count = 0

            # Step13: close docking 近距离偏左/偏右时，做“低频微转修正”，而不是一直 STOP。
            # 只在 docking_visual_gate 内生效，不影响远距离导航、RETURN_HOME、SEARCH_HOME。
            #
            # 注意：docking_visual_u_error_px 是图像符号，只用于日志观察；
            # 实际方向控制必须使用车体系 x_body。
            #
            # 为避免左右抖动，这里加入冷却时间：
            #   每隔 docking_visual_correction_interval 秒最多发一次微转；
            #   两次微转之间只发 STOP，等待视觉更新。
            now = time.time()
            interval = float(getattr(self, 'docking_visual_correction_interval', 0.85))
            last_t = float(getattr(self, 'last_docking_visual_correction_time', 0.0))

            # docking_visual_u_error_px is image-sign, not chassis/body-sign.
            # After /target_3d body-x sign correction, close docking correction must
            # use body-frame x whenever 3D is valid. If body x is unavailable,
            # do STOP only; do not steer from image u_error.
            try:
                x_close = float(t.get('x_body', t.get('x', float('nan'))))
            except Exception:
                x_close = float('nan')

            if math.isfinite(x_close):
                cmd = self.lateral_cmd_by_x(x_close)
            else:
                cmd = 'STOP'

            if now - last_t >= interval:
                if cmd in ['MICRO_LEFT', 'MICRO_RIGHT']:
                    if self.publish_pulse_cmd(cmd):
                        self.last_docking_visual_correction_time = now
                        self.get_logger().warn(
                            f'DOCKING_VISUAL_GATE offcenter pulse by body-x: '
                            f'state={dvs}, u_error_image={u_err:.1f}px, '
                            f'x_body={x_close:.3f}m, cmd={cmd}. '
                            f'STOP and stable resampling required next.'
                        )
                else:
                    self.publish_cmd('STOP')
                    self.get_logger().warn(
                        f'DOCKING_VISUAL_GATE offcenter but no valid body-x: '
                        f'state={dvs}, u_error_image={u_err:.1f}px. STOP only.'
                    )
            else:
                self.publish_cmd('STOP')
                self.get_logger().warn(
                    f'DOCKING_VISUAL_GATE offcenter wait: '
                    f'state={dvs}, u_error={u_err:.1f}px, next correction in '
                    f'{max(0.0, interval - (now - last_t)):.2f}s.'
                )

            return True

        if dvs == 'DOCKING_CLOSE_CENTER_NOT_READY' and not t.get('valid', False):
            self.arrived_ok_count = 0
            self.publish_cmd('STOP')
            self.waiting_after_pulse = False
            self.get_logger().info(
                f'DOCKING_VISUAL_GATE center visible but 3D invalid/not confirm-ready: '
                f'u_error={u_err:.1f}px. STOP and wait.'
            )
            return True

        # close visible but 3D still valid and not confirm-ready:
        # hand back to normal X/Z navigation.
        return False

    def handle_nav_logic(self, is_return: bool = False):
        prefix = 'RETURN ' if is_return else ''

        self.publish_target3d_target_id(force=False)

        # 障碍物 STOP 优先级高于 AprilTag 导航。
        if self.handle_obstacle_stop_only(prefix + 'NAV'):
            return

        if self.wait_after_pulse_if_needed():
            return

        # Step12: 近距离 AprilTag 视觉门控优先于“丢目标/重捕获”判断。
        # 只要 close docking 2D 可见，就不要误进 REACQUIRE。
        if self.handle_close_docking_visual_gate(is_return=is_return):
            return

        if not self.target3d_fresh():
            # /target_3d 暂不可用时，如果二维 AprilTag 仍可见，
            # 用 FAR_2D_GUIDANCE 先粗引导接近。
            if self.handle_far_2d_guidance(State.RETURN_HOME if is_return else State.NAV_TO_TAG):
                return

            if is_return:
                if not self.has_seen_home_once:
                    self.log_waiting('Waiting for home tag id=0 in /target_3d...')
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.start_reacquire(
                        State.RETURN_HOME,
                        'Home /target_3d lost too long in RETURN_HOME'
                    )
                return

            else:
                if not self.has_seen_target_once:
                    # Step21K：远距离阶段不能把“3D 暂时无效”直接判成“目标丢失”。
                    # 如果刚刚执行过 FAR_2D 微调，或者二维 AprilTag 刚刚看见过当前 id，
                    # 先保持 NAV_TO_TAG 并 STOP 等新图像，避免反复被踢回 REACQUIRE_TARGET。
                    now = time.time()
                    hold_until = float(getattr(self, 'far_2d_hold_until', 0.0))
                    recently_far2d = now < hold_until

                    recently_2d_same = False
                    try:
                        d = self.current_detection2d or {}
                        recently_2d_same = (
                            int(d.get('id', -999999)) == int(self.target_id)
                            and self.last_detection2d_time is not None
                            and (now - self.last_detection2d_time) <= max(float(self.detection2d_timeout), 1.40)
                        )
                    except Exception:
                        recently_2d_same = False

                    if recently_far2d or recently_2d_same:
                        self.publish_cmd('STOP')
                        self.log_waiting(
                            f'Initial target id={self.target_id} temporarily lacks valid /target_3d '
                            f'after FAR_2D/2D sighting; hold NAV_TO_TAG instead of REACQUIRE.'
                        )
                        return

                    # 初始阶段如果还没看到目标，不再无限原地等待；
                    # 等待少量时间后进入 REACQUIRE_TARGET，原地旋转搜索当前 target_id。
                    self.log_waiting(f'Waiting for target id={self.target_id} in /target_3d...')
                    if self.nav_start_time is not None and now - self.nav_start_time > self.lost_timeout:
                        self.start_reacquire(
                            State.NAV_TO_TAG,
                            f'Initial target id={self.target_id} not visible in NAV_TO_TAG'
                        )
                    return

                self.publish_cmd('STOP')
                if self.tag_lost_too_long():
                    self.start_reacquire(
                        State.NAV_TO_TAG,
                        'Target /target_3d lost too long in NAV_TO_TAG'
                    )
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
                    self.get_logger().info(
                        f'Home reached by /target_3d. X={t["x"]:.3f}m, '
                        f'Z={t["z"]:.3f}m. STATE=IDLE'
                    )
                else:
                    self.state = State.WAIT_CONFIRM
                    self.wait_start_time = time.time()
                    self.get_logger().info(
                        f'Arrived target by /target_3d. X={t["x"]:.3f}m, '
                        f'Z={t["z"]:.3f}m. STATE=WAIT_CONFIRM'
                    )
            return

        self.arrived_ok_count = 0

        if need_back and cmd == 'MICRO_BACKWARD':
            self.state = State.BACK_TO_FINAL_ALIGN
            self.back_recover_steps = 0
            self.back_return_mode = bool(is_return)
            self.publish_cmd('STOP')
            self.get_logger().info(
                f'Need back to FINAL_ALIGN. X={t["x"]:.3f}m, Z={t["z"]:.3f}m. '
                f'STATE=BACK_TO_FINAL_ALIGN'
            )
            return

        if bad_alignment:
            # 如果 /target_3d 仍有消息，但深度阶段是 DEPTH_INVALID / OUT_OF_RANGE，
            # 不直接 STOP；只要二维 AprilTag 仍可见，就交给 FAR_2D_GUIDANCE 粗引导。
            if phase in ['DEPTH_INVALID', 'OUT_OF_RANGE', 'APPROACH_FAR_BAD_X_USE_FAR_2D'] and self.handle_far_2d_guidance(
                State.RETURN_HOME if is_return else State.NAV_TO_TAG,
                allow_with_target3d=True
            ):
                return

            self.publish_cmd('STOP')
            self.log_waiting(
                f'{prefix}{phase}: bad alignment / invalid XZ. '
                f'STOP. X={t["x"]:.3f}m, Z={t["z"]:.3f}m'
            )
            return

        self.publish_pulse_cmd(cmd)

    def handle_back_to_final_align(self):
        self.publish_state()
        self.publish_target3d_target_id(force=False)

        if self.wait_after_pulse_if_needed():
            return

        if not self.target3d_fresh():
            self.publish_cmd('STOP')
            if self.tag_lost_too_long():
                self.start_reacquire(
                    State.BACK_TO_FINAL_ALIGN,
                    'Target /target_3d lost too long in BACK_TO_FINAL_ALIGN'
                )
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

    def try_exit_reacquire_if_target_seen(self):
        """
        Step14: REACQUIRE_TARGET 硬兜底退出条件。

        现象：
          target_3d_monitor 已经持续输出 id=2 / id=0 且 valid=true，
          但状态机仍停留在 REACQUIRE_TARGET，不断 SEARCH_LEFT，直到 timeout。

        目的：
          只要 /target_3d 新鲜、id 等于当前 self.target_id、valid=true，
          就立即退出 REACQUIRE_TARGET，回到原 return_state。
        """
        if self.state != State.REACQUIRE_TARGET:
            return False

        if not self.target3d_fresh():
            return False

        t = self.current_target3d
        if t is None:
            return False

        try:
            tid = int(t.get('id', -999))
            valid = bool(t.get('valid', False))
        except Exception:
            return False

        if (not valid) or tid != int(self.target_id):
            return False

        try:
            if int(self.target_id) != int(self.home_id):
                span_x = float(t.get('span_x', float('nan')))
                if (not math.isfinite(span_x)) or span_x < float(getattr(self, 'target3d_reacquire_min_span_px', 35.0)):
                    return False
        except Exception:
            return False

        # 根据目标 ID 选择默认返回状态。
        # ID0 返航时，如果 reacquire_return_state 丢失，默认回 RETURN_HOME；
        # ID2 任务时默认回 NAV_TO_TAG。
        try:
            if int(self.target_id) == 0 and hasattr(State, 'RETURN_HOME'):
                default_return_state = State.RETURN_HOME
            else:
                default_return_state = State.NAV_TO_TAG
        except Exception:
            default_return_state = State.NAV_TO_TAG

        return_state = getattr(self, 'reacquire_return_state', default_return_state)
        if not isinstance(return_state, State):
            return_state = default_return_state

        self.state = return_state

        # Step21L：从 REACQUIRE_TARGET 通过 target3d_callback 快速退出时，
        # 必须重置“新一轮导航获取窗口”。
        # 否则 nav_start_time 沿用任务最开始的旧时间，
        # 一回 NAV_TO_TAG 就会触发 Initial target not visible -> REACQUIRE。
        now2 = time.time()
        if return_state == State.NAV_TO_TAG:
            self.nav_start_time = now2
            self.has_seen_target_once = True
            self.target_seen_count = max(self.target_seen_count, self.min_seen_count)
            self.last_seen_time = now2
            self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)
            self.last_far_2d_cmd_time = 0.0
        elif return_state == State.RETURN_HOME:
            self.return_start_time = now2
            self.has_seen_home_once = True
            self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
            self.last_seen_time = now2
            self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)
            self.last_far_2d_cmd_time = 0.0

        self.reset_pulse_wait()
        self.waiting_after_pulse = False
        self.arrived_ok_count = 0

        if hasattr(self, 'reacquire_start_time'):
            self.reacquire_start_time = None
        if hasattr(self, 'last_reacquire_cmd_time'):
            self.last_reacquire_cmd_time = 0.0
        if hasattr(self, 'reacquire_backoff_steps_done'):
            self.reacquire_backoff_steps_done = 0

        # 先停一帧，避免上一条 SEARCH_LEFT/RIGHT 继续拖尾；
        # 下一轮 loop 再由 NAV_TO_TAG / RETURN_HOME 正常决策。
        # REACQUIRE_HARD_EXIT_STOP_SETTLE
        self.reacquire_hit_stop_until = time.time() + float(getattr(self, 'reacquire_hit_stop_duration', 0.45))
        self.publish_cmd('STOP')

        try:
            x = float(t.get('x', float('nan')))
            z = float(t.get('z', float('nan')))
            self.get_logger().info(
                f'REACQUIRE_TARGET HARD EXIT: found target_id={tid}, '
                f'valid={valid}, X={x:.3f}, Z={z:.3f}. '
                f'Return to {self.state.name}.'
            )
        except Exception:
            self.get_logger().info(
                f'REACQUIRE_TARGET HARD EXIT: found target_id={tid}. '
                f'Return to {self.state.name}.'
            )

        return True

    def force_exit_reacquire_on_target_hit(self, t, source: str = 'target3d_callback'):
        """
        Step15: REACQUIRE_TARGET 搜索中，只要 target_3d_callback 收到当前目标，
        立即抢占退出搜索态，并先 STOP 一个短暂 settle 窗口。

        解决现象：
          相机已经扫到 ID，UI last_target_3d_update 已刷新，
          但小车还继续原地旋转几次才停下。

        原因：
          REACQUIRE_TARGET 的搜索命令是周期脉冲；
          目标恢复时如果只等 loop 下一轮处理，或底盘还在执行上一条 SEARCH，
          实车会出现明显滞后。

        策略：
          当前目标一恢复：
            1. 立即切回 reacquire_return_state；
            2. 立即发布 STOP；
            3. 设置 0.45s stop settle，避免上一条 SEARCH 拖尾；
            4. 下一轮再由 NAV_TO_TAG / RETURN_HOME 正常决策。
        """
        if self.state != State.REACQUIRE_TARGET:
            return False

        if t is None:
            return False

        try:
            tid = int(t.get('id', -999))
            valid = bool(t.get('valid', False))
        except Exception:
            return False

        if (not valid) or tid != int(self.target_id):
            return False

        try:
            if int(self.target_id) != int(self.home_id):
                span_x = float(t.get('span_x', float('nan')))
                if (not math.isfinite(span_x)) or span_x < float(getattr(self, 'target3d_reacquire_min_span_px', 35.0)):
                    return False
        except Exception:
            return False

        try:
            if int(self.target_id) == 0 and hasattr(State, 'RETURN_HOME'):
                default_return_state = State.RETURN_HOME
            else:
                default_return_state = State.NAV_TO_TAG
        except Exception:
            default_return_state = State.NAV_TO_TAG

        return_state = getattr(self, 'reacquire_return_state', default_return_state)
        if not isinstance(return_state, State):
            return_state = default_return_state

        self.state = return_state
        self.reset_pulse_wait()
        self.waiting_after_pulse = False
        self.arrived_ok_count = 0

        if hasattr(self, 'reacquire_start_time'):
            self.reacquire_start_time = None
        if hasattr(self, 'last_reacquire_cmd_time'):
            self.last_reacquire_cmd_time = 0.0
        if hasattr(self, 'reacquire_backoff_steps_done'):
            self.reacquire_backoff_steps_done = 0

        duration = float(getattr(self, 'reacquire_hit_stop_duration', 0.45))
        self.reacquire_hit_stop_until = time.time() + duration

        # 立即抢占搜索命令。底盘会执行 STOP；下一轮 loop 的 settle 窗口继续补 STOP。
        self.publish_cmd('STOP')

        try:
            x = float(t.get('x', float('nan')))
            z = float(t.get('z', float('nan')))
            self.get_logger().info(
                f'REACQUIRE_TARGET CALLBACK HIT: source={source}, '
                f'found target_id={tid}, X={x:.3f}, Z={z:.3f}. '
                f'STOP settle {duration:.2f}s, return to {self.state.name}.'
            )
        except Exception:
            self.get_logger().info(
                f'REACQUIRE_TARGET CALLBACK HIT: source={source}, '
                f'found target_id={tid}. STOP settle {duration:.2f}s, '
                f'return to {self.state.name}.'
            )

        return True

    def loop(self):
        # REACQUIRE_CALLBACK_STOP_SETTLE
        # target_3d_callback 刚刚扫到目标并退出 REACQUIRE 后，先保持短暂 STOP，
        # 避免上一条 SEARCH_LEFT/RIGHT 脉冲拖尾。
        if time.time() < float(getattr(self, 'reacquire_hit_stop_until', 0.0)):
            self.publish_cmd('STOP')
            return

        self.publish_state()

        # OBSTACLE GLOBAL STOP priority.
        # 第二步：运动相关状态下，只要前方进入 STOP 区，状态机立即发布 STOP。
        # 这里不做绕障，不修改底盘控制，只验证“检测到障碍物后 /nav_cmd 能否变 STOP”。
        if self.obstacle_guard_motion_state():
            if self.handle_obstacle_stop_only(f'GLOBAL_{self.state.name}'):
                return

        if self.state == State.IDLE:
            self.publish_cmd('STOP')
            return

        if self.state == State.NAV_TO_TAG:
            self.handle_nav_logic(is_return=False)
            return

        if self.state == State.WAIT_CONFIRM:
            self.publish_cmd('STOP')
            if self.wait_timeout > 0.0 and self.wait_start_time is not None:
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
                    'STATE=WAIT_HOME_VISIBLE. Switch target_id=0 and wait while stopped.'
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


            # Step21J：SEARCH_HOME 阶段不能只等有效 3D。
            # 只要二维已经看到 home id=0，就说明目标已经被相机扫到；
            # 此时应进入 RETURN_HOME，由 RETURN_HOME 内部继续用 FAR_2D 或 3D 决策。
            if self.detection2d_fresh():
                self.publish_cmd('STOP')
                self.has_seen_home_once = True
                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)
                self.return_start_time = time.time()
                self.last_wait_log_time = 0.0
                self.reset_pulse_wait()
                self.arrived_ok_count = 0
                self.back_recover_steps = 0
                self.state = State.RETURN_HOME
                d = self.current_detection2d or {}
                self.get_logger().info(
                    'STEP21J: Home id=0 visible in 2D/target_3d observe_only. '
                    f'STATE=RETURN_HOME, u={float(d.get("u", float("nan"))):.1f}, '
                    f'v={float(d.get("v", float("nan"))):.1f}.'
                )
                return

            # 搜索 home 时也要避开正前方障碍物，第一阶段只 STOP。
            if self.handle_obstacle_stop_only('SEARCH_HOME'):
                return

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

            # V15 HOME SEARCH:
            # Low-frequency pulse search for home id=0.
            interval = float(getattr(self, 'search_cmd_interval', 1.60))
            cmd = str(getattr(self, 'search_cmd', 'SEARCH_LEFT'))

            if now - self.last_search_cmd_time >= interval:
                self.last_search_cmd_time = now
                if cmd not in ['SEARCH_LEFT', 'SEARCH_RIGHT']:
                    cmd = 'SEARCH_LEFT'

                self.publish_cmd(cmd)
                self.get_logger().info(
                    f'[V15_SEARCH_HOME] publish cmd={cmd}, '
                    f'target_id={self.target_id}, interval={interval:.2f}s.'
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

        if self.state == State.REACQUIRE_TARGET:
            # Step14: 视觉层已经重新看到当前 target_id 时，立即退出 REACQUIRE。
            if self.try_exit_reacquire_if_target_seen():
                return
            self.handle_reacquire_target()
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
