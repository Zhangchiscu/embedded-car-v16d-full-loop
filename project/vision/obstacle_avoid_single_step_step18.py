#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
obstacle_avoid_single_step_step18.py

Step18：单步式左右避障测试节点。

作用：
  订阅 /obstacle_state、/robot_state、/target_3d、/nav_cmd；
  当机器人处于 NAV_TO_TAG、前方障碍物触发 STOP/WARN、free_side 连续稳定后，
  额外发布一个很短的避障动作序列：

    STOP
    → SEARCH_LEFT / SEARCH_RIGHT 一小步
    → STOP 等待
    → FORWARD_STEP 一步
    → STOP
    → 冷却
    → 交还 AprilTag 状态机继续导航

重要边界：
  1. 只在 robot_state=NAV_TO_TAG 生效；
  2. 只对 ID2 去程生效；
  3. 靠近 AprilTag docking 阶段不触发；
  4. REACQUIRE_TARGET / RETURN_HOME / SEARCH_HOME / WAIT_CONFIRM 不触发；
  5. 这是独立测试节点，不修改 main_state_target3d.py；
  6. 发现异常，Ctrl+C 关闭本节点即可恢复原闭环。

注意：
  该节点会发布 /nav_cmd。测试时必须有人看车。
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ObstacleAvoidSingleStep(Node):
    def __init__(self):
        super().__init__('obstacle_avoid_single_step_step18')

        # ===== 启用条件 =====
        self.declare_parameter('target_id_for_avoid', 2)
        self.declare_parameter('allowed_robot_state', 'NAV_TO_TAG')
        self.declare_parameter('obstacle_timeout', 0.80)
        self.declare_parameter('stable_frames_required', 3)

        # 是否把 WARN 也当作需要绕障。第一版建议 True，因为 chassis 层通常也会拦截 WARN 下的 FORWARD_STEP。
        self.declare_parameter('trigger_on_warn', True)

        # 靠近 AprilTag 目标时禁止绕障，避免把目标板/底座当障碍物绕开。
        self.declare_parameter('ignore_when_docking_close', True)
        self.declare_parameter('docking_close_z_limit', 0.80)
        self.declare_parameter('docking_close_span_px', 180.0)

        # 动作时序：第一版保守、短动作。
        self.declare_parameter('pre_stop_time', 0.25)
        self.declare_parameter('turn_wait_time', 0.75)
        self.declare_parameter('forward_wait_time', 0.85)
        self.declare_parameter('final_stop_time', 0.30)
        self.declare_parameter('cooldown_time', 2.20)

        # 对抗状态机 10Hz /nav_cmd 覆盖的轻量重复发布。
        # 不是连续运动，只是在一个很短窗口内重复发同一个脉冲命令，提高底盘接收到该命令的概率。
        self.declare_parameter('burst_count', 3)
        self.declare_parameter('burst_interval', 0.035)

        # 日志节流。
        self.declare_parameter('print_interval', 0.40)

        self.target_id_for_avoid = int(self.get_parameter('target_id_for_avoid').value)
        self.allowed_robot_state = str(self.get_parameter('allowed_robot_state').value)
        self.obstacle_timeout = float(self.get_parameter('obstacle_timeout').value)
        self.stable_frames_required = int(self.get_parameter('stable_frames_required').value)
        self.trigger_on_warn = bool(self.get_parameter('trigger_on_warn').value)

        self.ignore_when_docking_close = bool(self.get_parameter('ignore_when_docking_close').value)
        self.docking_close_z_limit = float(self.get_parameter('docking_close_z_limit').value)
        self.docking_close_span_px = float(self.get_parameter('docking_close_span_px').value)

        self.pre_stop_time = float(self.get_parameter('pre_stop_time').value)
        self.turn_wait_time = float(self.get_parameter('turn_wait_time').value)
        self.forward_wait_time = float(self.get_parameter('forward_wait_time').value)
        self.final_stop_time = float(self.get_parameter('final_stop_time').value)
        self.cooldown_time = float(self.get_parameter('cooldown_time').value)

        self.burst_count = int(self.get_parameter('burst_count').value)
        self.burst_interval = float(self.get_parameter('burst_interval').value)
        self.print_interval = float(self.get_parameter('print_interval').value)

        # ===== 缓存 =====
        self.obstacle = None
        self.obstacle_t = 0.0
        self.robot_state = 'UNKNOWN'
        self.nav_cmd = 'UNKNOWN'
        self.target3d = None
        self.target3d_t = 0.0

        self.last_free_side = None
        self.free_side_count = 0
        self.last_print_t = 0.0

        # 避障序列状态。
        self.avoid_active = False
        self.avoid_stage = 'IDLE'
        self.avoid_side = None
        self.avoid_stage_start = 0.0
        self.cooldown_until = 0.0

        self.nav_pub = self.create_publisher(String, '/nav_cmd', 10)

        self.create_subscription(String, '/obstacle_state', self.on_obstacle_state, 10)
        self.create_subscription(String, '/robot_state', self.on_robot_state, 10)
        self.create_subscription(String, '/nav_cmd', self.on_nav_cmd, 10)
        self.create_subscription(String, '/target_3d', self.on_target3d, 10)

        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().warn(
            'Step18 single-step obstacle avoidance started. '
            'This node WILL publish /nav_cmd. Keep emergency stop ready.'
        )

    # ===== topic callbacks =====

    def on_obstacle_state(self, msg: String):
        try:
            self.obstacle = json.loads(msg.data)
            self.obstacle_t = time.time()
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse /obstacle_state JSON: {exc}')

    def on_robot_state(self, msg: String):
        self.robot_state = str(msg.data)

    def on_nav_cmd(self, msg: String):
        self.nav_cmd = str(msg.data)

    def on_target3d(self, msg: String):
        try:
            self.target3d = json.loads(msg.data)
            self.target3d_t = time.time()
        except Exception:
            return

    # ===== utility =====

    def publish_nav(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.nav_pub.publish(msg)

    def publish_burst(self, cmd: str):
        count = max(1, int(self.burst_count))
        for i in range(count):
            self.publish_nav(cmd)
            if i < count - 1 and self.burst_interval > 0:
                time.sleep(self.burst_interval)

    @staticmethod
    def get_bool(d, keys, default=False):
        for k in keys:
            if k in d:
                return bool(d.get(k))
        return default

    @staticmethod
    def get_float(d, keys, default=float('nan')):
        for k in keys:
            if k in d:
                try:
                    return float(d.get(k))
                except Exception:
                    return default
        return default

    @staticmethod
    def get_str(d, keys, default='UNKNOWN'):
        for k in keys:
            if k in d and d.get(k) is not None:
                return str(d.get(k))
        return default

    def obstacle_fresh(self):
        return self.obstacle is not None and (time.time() - self.obstacle_t) <= self.obstacle_timeout

    def target3d_fresh(self):
        return self.target3d is not None and (time.time() - self.target3d_t) <= 1.0

    def is_docking_close(self):
        if not self.ignore_when_docking_close:
            return False
        if not self.target3d_fresh():
            return False

        t = self.target3d or {}

        try:
            tid = int(t.get('id', -999))
            active_id = int(t.get('active_target_id', tid))
        except Exception:
            tid = -999
            active_id = -999

        if tid != self.target_id_for_avoid and active_id != self.target_id_for_avoid:
            return False

        docking_visual_state = str(t.get('docking_visual_state', 'NORMAL_TRACKING'))
        if docking_visual_state.startswith('DOCKING_CLOSE'):
            return True

        z = self.get_float(t, ['z', 'Z'], float('nan'))
        span_x = self.get_float(t, ['span_x'], float('nan'))

        if math.isfinite(z) and z <= self.docking_close_z_limit:
            return True
        if math.isfinite(span_x) and span_x >= self.docking_close_span_px:
            return True

        return False

    def parse_obstacle(self):
        obs = self.obstacle or {}
        level = self.get_str(obs, ['level'], 'UNKNOWN').upper()
        has_obstacle = self.get_bool(obs, ['has_obstacle', 'obstacle', 'obs'], False)
        free_side = self.get_str(obs, ['free_side', 'free'], 'UNKNOWN').upper()
        hint = self.get_str(obs, ['action_hint', 'hint', 'recommended_cmd', 'cmd'], 'UNKNOWN')
        c = self.get_float(obs, ['center_near_m', 'center', 'C'], float('nan'))
        l = self.get_float(obs, ['left_near_m', 'left', 'L'], float('nan'))
        r = self.get_float(obs, ['right_near_m', 'right', 'R'], float('nan'))
        return level, has_obstacle, free_side, hint, c, l, r

    def update_free_side_stability(self, free_side: str):
        if free_side == self.last_free_side:
            self.free_side_count += 1
        else:
            self.last_free_side = free_side
            self.free_side_count = 1
        return self.free_side_count

    def can_trigger_avoidance(self):
        now = time.time()

        if now < self.cooldown_until:
            return False, 'COOLDOWN'

        if self.robot_state != self.allowed_robot_state:
            return False, f'robot_state={self.robot_state}, not {self.allowed_robot_state}'

        if self.is_docking_close():
            return False, 'DOCKING_CLOSE_SUPPRESSED'

        if not self.obstacle_fresh():
            return False, 'obstacle_state stale or missing'

        level, has_obstacle, free_side, hint, c, l, r = self.parse_obstacle()

        trigger_levels = ['STOP', 'WARN'] if self.trigger_on_warn else ['STOP']
        if (not has_obstacle) or level not in trigger_levels:
            return False, f'no trigger obstacle: level={level}, obs={has_obstacle}'

        if free_side not in ['LEFT', 'RIGHT']:
            return False, f'free_side={free_side}, not LEFT/RIGHT'

        stable_count = self.update_free_side_stability(free_side)
        if stable_count < self.stable_frames_required:
            return False, (
                f'waiting free_side stable: {free_side} '
                f'{stable_count}/{self.stable_frames_required}'
            )

        return True, (
            f'level={level}, free_side={free_side}, stable={stable_count}/'
            f'{self.stable_frames_required}, hint={hint}, '
            f'C={c:.2f}, L={l:.2f}, R={r:.2f}'
        )

    def start_avoidance(self, side: str, reason: str):
        self.avoid_active = True
        self.avoid_stage = 'PRE_STOP'
        self.avoid_side = side
        self.avoid_stage_start = time.time()

        self.publish_burst('STOP')
        self.get_logger().warn(
            f'AVOID_STEP18 START side={side}. {reason}. '
            f'Stage=PRE_STOP.'
        )

    def cancel_avoidance(self, reason: str):
        if self.avoid_active:
            self.publish_burst('STOP')
            self.get_logger().warn(f'AVOID_STEP18 CANCEL: {reason}')
        self.avoid_active = False
        self.avoid_stage = 'IDLE'
        self.avoid_side = None
        self.cooldown_until = time.time() + self.cooldown_time

    def run_avoidance_sequence(self):
        """
        非阻塞式动作序列。
        每个阶段只做一个很短动作，然后等待。
        """
        now = time.time()

        # 执行期间如果已经不在 NAV_TO_TAG 或进入 docking close，立即取消。
        if self.robot_state != self.allowed_robot_state:
            self.cancel_avoidance(f'robot_state changed to {self.robot_state}')
            return True

        if self.is_docking_close():
            self.cancel_avoidance('docking close detected during avoid sequence')
            return True

        side = self.avoid_side
        if side not in ['LEFT', 'RIGHT']:
            self.cancel_avoidance(f'invalid avoid_side={side}')
            return True

        if self.avoid_stage == 'PRE_STOP':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.pre_stop_time:
                turn_cmd = 'SEARCH_LEFT' if side == 'LEFT' else 'SEARCH_RIGHT'
                self.publish_burst(turn_cmd)
                self.avoid_stage = 'TURN_WAIT'
                self.avoid_stage_start = now
                self.get_logger().warn(
                    f'AVOID_STEP18 TURN side={side}, cmd={turn_cmd}.'
                )
            return True

        if self.avoid_stage == 'TURN_WAIT':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.turn_wait_time:
                self.publish_burst('FORWARD_STEP')
                self.avoid_stage = 'FORWARD_WAIT'
                self.avoid_stage_start = now
                self.get_logger().warn(
                    'AVOID_STEP18 FORWARD_STEP after side turn. '
                    'If chassis still sees obstacle, it may block this forward command.'
                )
            return True

        if self.avoid_stage == 'FORWARD_WAIT':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.forward_wait_time:
                self.publish_burst('STOP')
                self.avoid_stage = 'FINAL_STOP'
                self.avoid_stage_start = now
                self.get_logger().warn('AVOID_STEP18 FINAL_STOP.')
            return True

        if self.avoid_stage == 'FINAL_STOP':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.final_stop_time:
                self.avoid_active = False
                self.avoid_stage = 'IDLE'
                self.cooldown_until = now + self.cooldown_time
                self.get_logger().warn(
                    f'AVOID_STEP18 DONE. Cooldown {self.cooldown_time:.1f}s. '
                    'Return control to AprilTag navigation.'
                )
            return True

        self.cancel_avoidance(f'unknown avoid_stage={self.avoid_stage}')
        return True

    def loop(self):
        if self.avoid_active:
            self.run_avoidance_sequence()
            return

        can, reason = self.can_trigger_avoidance()

        now = time.time()
        if now - self.last_print_t >= self.print_interval:
            self.last_print_t = now
            if can:
                level, has_obstacle, free_side, hint, c, l, r = self.parse_obstacle()
                self.get_logger().warn(
                    f'AVOID_STEP18 READY side={free_side}. {reason}'
                )
            else:
                self.get_logger().info(f'AVOID_STEP18 IDLE. {reason}')

        if can:
            _, _, free_side, _, _, _, _ = self.parse_obstacle()
            self.start_avoidance(free_side, reason)


def main():
    rclpy.init()
    node = ObstacleAvoidSingleStep()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_burst('STOP')
    finally:
        node.publish_burst('STOP')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
