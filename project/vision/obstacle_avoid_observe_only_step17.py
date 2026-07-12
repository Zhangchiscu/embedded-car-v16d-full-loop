#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Step17：左右避障 observe-only 决策验证节点。
只订阅话题、打印“如果要避障，应该往哪边走”。
不发布 /nav_cmd，不控制底盘，不改状态机。
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ObstacleAvoidObserveOnly(Node):
    def __init__(self):
        super().__init__('obstacle_avoid_observe_only_step17')

        self.declare_parameter('enable_only_nav_to_tag', True)
        self.declare_parameter('target_id_for_avoid', 2)
        self.declare_parameter('obstacle_timeout', 0.80)
        self.declare_parameter('ignore_when_docking_close', True)
        self.declare_parameter('docking_close_z_limit', 0.80)
        self.declare_parameter('docking_close_span_px', 180.0)
        self.declare_parameter('stable_frames_required', 3)
        self.declare_parameter('print_interval', 0.40)

        self.enable_only_nav_to_tag = bool(self.get_parameter('enable_only_nav_to_tag').value)
        self.target_id_for_avoid = int(self.get_parameter('target_id_for_avoid').value)
        self.obstacle_timeout = float(self.get_parameter('obstacle_timeout').value)
        self.ignore_when_docking_close = bool(self.get_parameter('ignore_when_docking_close').value)
        self.docking_close_z_limit = float(self.get_parameter('docking_close_z_limit').value)
        self.docking_close_span_px = float(self.get_parameter('docking_close_span_px').value)
        self.stable_frames_required = int(self.get_parameter('stable_frames_required').value)
        self.print_interval = float(self.get_parameter('print_interval').value)

        self.obstacle = None
        self.obstacle_t = 0.0
        self.robot_state = 'UNKNOWN'
        self.nav_cmd = 'UNKNOWN'
        self.target3d = None
        self.target3d_t = 0.0
        self.last_print_t = 0.0
        self.last_free_side = None
        self.free_side_count = 0

        self.create_subscription(String, '/obstacle_state', self.on_obstacle_state, 10)
        self.create_subscription(String, '/obstacle_brief', self.on_obstacle_brief, 10)
        self.create_subscription(String, '/robot_state', self.on_robot_state, 10)
        self.create_subscription(String, '/nav_cmd', self.on_nav_cmd, 10)
        self.create_subscription(String, '/target_3d', self.on_target3d, 10)

        self.timer = self.create_timer(0.10, self.loop)

        self.get_logger().info(
            'Step17 obstacle avoid observe-only started. '
            'This node will NOT publish /nav_cmd.'
        )

    def on_obstacle_state(self, msg: String):
        try:
            self.obstacle = json.loads(msg.data)
            self.obstacle_t = time.time()
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse /obstacle_state JSON: {exc}')

    def on_obstacle_brief(self, msg: String):
        pass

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

    def classify_decision(self):
        now = time.time()

        if self.obstacle is None or (now - self.obstacle_t) > self.obstacle_timeout:
            return 'NO_OBSTACLE_DATA', 'IGNORE', 'obstacle_state stale or missing'

        obs = self.obstacle

        level = self.get_str(obs, ['level'], 'UNKNOWN')
        has_obstacle = self.get_bool(obs, ['has_obstacle', 'obstacle', 'obs'], False)
        free_side = self.get_str(obs, ['free_side', 'free'], 'UNKNOWN').upper()
        hint = self.get_str(obs, ['action_hint', 'hint', 'recommended_cmd', 'cmd'], 'UNKNOWN')

        c = self.get_float(obs, ['center_near_m', 'center', 'C'], float('nan'))
        l = self.get_float(obs, ['left_near_m', 'left', 'L'], float('nan'))
        r = self.get_float(obs, ['right_near_m', 'right', 'R'], float('nan'))

        if self.enable_only_nav_to_tag and self.robot_state != 'NAV_TO_TAG':
            return 'NOT_NAV_TO_TAG', 'IGNORE', (
                f'robot_state={self.robot_state}; only observe avoid decision in NAV_TO_TAG'
            )

        if self.is_docking_close():
            return 'DOCKING_CLOSE', 'IGNORE', (
                'AprilTag close docking detected; avoid decision suppressed'
            )

        if not has_obstacle or level not in ['STOP', 'WARN']:
            return 'CLEAR_OR_NOT_BLOCKING', 'IGNORE', (
                f'level={level}, obs={has_obstacle}, C={c:.2f}, L={l:.2f}, R={r:.2f}'
            )

        if free_side == self.last_free_side:
            self.free_side_count += 1
        else:
            self.last_free_side = free_side
            self.free_side_count = 1

        stable = self.free_side_count >= self.stable_frames_required

        if free_side == 'LEFT':
            decision = 'WOULD_TURN_LEFT' if stable else 'WAIT_FREE_SIDE_STABLE'
        elif free_side == 'RIGHT':
            decision = 'WOULD_TURN_RIGHT' if stable else 'WAIT_FREE_SIDE_STABLE'
        elif free_side == 'BLOCKED':
            decision = 'BLOCKED_STOP'
        else:
            decision = 'UNKNOWN_STOP'

        reason = (
            f'level={level}, obs={has_obstacle}, free_side={free_side}, '
            f'stable={self.free_side_count}/{self.stable_frames_required}, '
            f'hint={hint}, C={c:.2f}, L={l:.2f}, R={r:.2f}, nav_cmd={self.nav_cmd}'
        )
        return 'FRONT_OBSTACLE', decision, reason

    def loop(self):
        now = time.time()
        if now - self.last_print_t < self.print_interval:
            return
        self.last_print_t = now

        case, decision, reason = self.classify_decision()

        if decision.startswith('WOULD_') or decision in [
            'BLOCKED_STOP',
            'UNKNOWN_STOP',
            'WAIT_FREE_SIDE_STABLE',
        ]:
            self.get_logger().warn(
                f'OBS_AVOID_OBSERVE case={case}, decision={decision}. {reason}'
            )
        else:
            self.get_logger().info(
                f'OBS_AVOID_OBSERVE case={case}, decision={decision}. {reason}'
            )


def main():
    rclpy.init()
    node = ObstacleAvoidObserveOnly()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
