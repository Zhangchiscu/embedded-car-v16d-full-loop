#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
obstacle_avoid_bypass_hold_step19.py

Step19：bypass-hold 左右避障独立测试节点。

解决 Step18 的问题：
  Step18 只执行一次“转向 + 前进”就释放控制权；
  AprilTag 导航会立刻把小车重新拉回目标中心线，导致又回到障碍物前。

Step19 的策略：
  遇到障碍物后，进入 AVOID_BYPASS_LEFT / AVOID_BYPASS_RIGHT 锁定模式；
  在障碍物没有连续 CLEAR、且没有完成最少前进步数前，不释放给 AprilTag 对齐。
  绕障期间持续用 STOP 抑制普通导航命令的拖尾，只在需要时发短脉冲：
      SEARCH_LEFT / SEARCH_RIGHT
      FORWARD_STEP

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


class ObstacleAvoidBypassHold(Node):
    def __init__(self):
        super().__init__('obstacle_avoid_bypass_hold_step19')

        # ===== 触发条件 =====
        self.declare_parameter('target_id_for_avoid', 2)
        self.declare_parameter('allowed_robot_state', 'NAV_TO_TAG')
        self.declare_parameter('obstacle_timeout', 0.80)
        self.declare_parameter('stable_frames_required', 3)

        # 是否 WARN 也触发避障。当前建议 True，因为 WARN 下底盘可能已经拦截 FORWARD_STEP。
        self.declare_parameter('trigger_on_warn', True)

        # 靠近 AprilTag 目标时禁止绕障，避免把目标板/底座当障碍物绕开。
        self.declare_parameter('ignore_when_docking_close', True)
        self.declare_parameter('docking_close_z_limit', 0.80)
        self.declare_parameter('docking_close_span_px', 180.0)

        # ===== bypass-hold 关键参数 =====
        # 最少保持时间：防止刚转开一点就释放，马上被 AprilTag 横向对齐拉回去。
        self.declare_parameter('min_bypass_hold_time', 2.2)

        # 至少前进几步后才允许释放。第一版建议 2。
        self.declare_parameter('min_forward_steps_before_release', 2)

        # obstacle 连续 CLEAR 几帧才释放。
        self.declare_parameter('clear_frames_required', 5)

        # 如果中心距离大于该值，也认为基本清开；但仍需满足 clear_frames 与 min_forward_steps。
        self.declare_parameter('clear_center_m', 0.85)

        # 侧向转向最多尝试次数，防止无限绕。
        self.declare_parameter('max_turn_pulses', 5)

        # 总 bypass 超时，防止卡死。
        self.declare_parameter('max_bypass_time', 12.0)

        # ===== 动作时序 =====
        self.declare_parameter('pre_stop_time', 0.25)
        self.declare_parameter('turn_settle_time', 0.70)
        self.declare_parameter('forward_settle_time', 0.85)
        self.declare_parameter('eval_stop_time', 0.20)
        self.declare_parameter('final_stop_time', 0.35)
        self.declare_parameter('cooldown_time', 2.5)

        # 发布同一个脉冲命令的短 burst，降低被状态机同话题命令覆盖的概率。
        self.declare_parameter('burst_count', 3)
        self.declare_parameter('burst_interval', 0.035)

        self.declare_parameter('print_interval', 0.40)

        # ===== 读取参数 =====
        self.target_id_for_avoid = int(self.get_parameter('target_id_for_avoid').value)
        self.allowed_robot_state = str(self.get_parameter('allowed_robot_state').value)
        self.obstacle_timeout = float(self.get_parameter('obstacle_timeout').value)
        self.stable_frames_required = int(self.get_parameter('stable_frames_required').value)
        self.trigger_on_warn = bool(self.get_parameter('trigger_on_warn').value)

        self.ignore_when_docking_close = bool(self.get_parameter('ignore_when_docking_close').value)
        self.docking_close_z_limit = float(self.get_parameter('docking_close_z_limit').value)
        self.docking_close_span_px = float(self.get_parameter('docking_close_span_px').value)

        self.min_bypass_hold_time = float(self.get_parameter('min_bypass_hold_time').value)
        self.min_forward_steps_before_release = int(self.get_parameter('min_forward_steps_before_release').value)
        self.clear_frames_required = int(self.get_parameter('clear_frames_required').value)
        self.clear_center_m = float(self.get_parameter('clear_center_m').value)
        self.max_turn_pulses = int(self.get_parameter('max_turn_pulses').value)
        self.max_bypass_time = float(self.get_parameter('max_bypass_time').value)

        self.pre_stop_time = float(self.get_parameter('pre_stop_time').value)
        self.turn_settle_time = float(self.get_parameter('turn_settle_time').value)
        self.forward_settle_time = float(self.get_parameter('forward_settle_time').value)
        self.eval_stop_time = float(self.get_parameter('eval_stop_time').value)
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

        # ===== bypass 状态 =====
        self.avoid_active = False
        self.avoid_stage = 'IDLE'
        self.avoid_side = None
        self.avoid_stage_start = 0.0
        self.avoid_start_time = 0.0

        self.turn_pulses_done = 0
        self.forward_steps_done = 0
        self.clear_count = 0

        self.cooldown_until = 0.0

        self.nav_pub = self.create_publisher(String, '/nav_cmd', 10)

        self.create_subscription(String, '/obstacle_state', self.on_obstacle_state, 10)
        self.create_subscription(String, '/robot_state', self.on_robot_state, 10)
        self.create_subscription(String, '/nav_cmd', self.on_nav_cmd, 10)
        self.create_subscription(String, '/target_3d', self.on_target3d, 10)

        self.timer = self.create_timer(0.05, self.loop)

        self.get_logger().warn(
            'Step19 bypass-hold obstacle avoidance started. '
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

    def target_id_matches(self):
        """
        如果 target_3d 新鲜，则要求当前导航对象为 ID2；
        如果 target_3d 暂时不新鲜，则不单独否决，交给 robot_state=NAV_TO_TAG 约束。
        """
        if not self.target3d_fresh():
            return True

        t = self.target3d or {}
        try:
            tid = int(t.get('id', -999))
            active_id = int(t.get('active_target_id', tid))
        except Exception:
            return True

        return tid == self.target_id_for_avoid or active_id == self.target_id_for_avoid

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

    def obstacle_is_clear_now(self):
        if not self.obstacle_fresh():
            return False

        level, has_obstacle, free_side, hint, c, l, r = self.parse_obstacle()

        if (not has_obstacle) or level == 'CLEAR':
            return True

        if math.isfinite(c) and c >= self.clear_center_m:
            return True

        return False

    def obstacle_is_blocking_now(self):
        if not self.obstacle_fresh():
            return True

        level, has_obstacle, free_side, hint, c, l, r = self.parse_obstacle()
        blocking_levels = ['STOP', 'WARN'] if self.trigger_on_warn else ['STOP']
        return has_obstacle and level in blocking_levels

    def can_trigger_avoidance(self):
        now = time.time()

        if now < self.cooldown_until:
            return False, 'COOLDOWN'

        if self.robot_state != self.allowed_robot_state:
            return False, f'robot_state={self.robot_state}, not {self.allowed_robot_state}'

        if not self.target_id_matches():
            return False, 'target_id is not ID2'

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

    # ===== bypass state machine =====

    def enter_stage(self, stage: str):
        self.avoid_stage = stage
        self.avoid_stage_start = time.time()

        if stage == 'PRE_STOP':
            self.publish_burst('STOP')

        elif stage == 'TURN_PULSE':
            turn_cmd = 'SEARCH_LEFT' if self.avoid_side == 'LEFT' else 'SEARCH_RIGHT'
            self.turn_pulses_done += 1
            self.publish_burst(turn_cmd)
            self.get_logger().warn(
                f'AVOID_STEP19 TURN side={self.avoid_side}, cmd={turn_cmd}, '
                f'turn_pulses={self.turn_pulses_done}/{self.max_turn_pulses}.'
            )
            self.enter_stage('TURN_SETTLE')

        elif stage == 'FORWARD_PULSE':
            self.forward_steps_done += 1
            self.publish_burst('FORWARD_STEP')
            self.get_logger().warn(
                f'AVOID_STEP19 FORWARD_STEP, '
                f'forward_steps={self.forward_steps_done}/'
                f'{self.min_forward_steps_before_release}. '
                'If chassis still sees obstacle, it may block this command.'
            )
            self.enter_stage('FORWARD_SETTLE')

        elif stage == 'FINAL_STOP':
            self.publish_burst('STOP')

    def start_avoidance(self, side: str, reason: str):
        self.avoid_active = True
        self.avoid_side = side
        self.avoid_start_time = time.time()
        self.turn_pulses_done = 0
        self.forward_steps_done = 0
        self.clear_count = 0

        self.get_logger().warn(
            f'AVOID_STEP19 START bypass-hold side={side}. {reason}. '
            'AprilTag lateral alignment will be suppressed until obstacle is cleared.'
        )
        self.enter_stage('PRE_STOP')

    def finish_avoidance(self, reason: str):
        self.publish_burst('STOP')
        self.get_logger().warn(
            f'AVOID_STEP19 DONE. reason={reason}. '
            f'forward_steps={self.forward_steps_done}, '
            f'turn_pulses={self.turn_pulses_done}. '
            f'Cooldown {self.cooldown_time:.1f}s. Return control to AprilTag navigation.'
        )
        self.avoid_active = False
        self.avoid_stage = 'IDLE'
        self.avoid_side = None
        self.cooldown_until = time.time() + self.cooldown_time

    def cancel_avoidance(self, reason: str):
        self.publish_burst('STOP')
        self.get_logger().warn(
            f'AVOID_STEP19 CANCEL. reason={reason}. '
            f'forward_steps={self.forward_steps_done}, turn_pulses={self.turn_pulses_done}.'
        )
        self.avoid_active = False
        self.avoid_stage = 'IDLE'
        self.avoid_side = None
        self.cooldown_until = time.time() + self.cooldown_time

    def release_conditions_met(self):
        hold_time = time.time() - self.avoid_start_time
        return (
            hold_time >= self.min_bypass_hold_time
            and self.forward_steps_done >= self.min_forward_steps_before_release
            and self.clear_count >= self.clear_frames_required
        )

    def run_avoidance_sequence(self):
        now = time.time()

        # 避障期间继续抢占状态机横向对齐命令：非动作阶段持续 STOP。
        # 但如果状态机已经离开 NAV_TO_TAG，则立即释放。
        if self.robot_state != self.allowed_robot_state:
            self.cancel_avoidance(f'robot_state changed to {self.robot_state}')
            return True

        if self.is_docking_close():
            self.finish_avoidance('docking close detected; release to docking visual gate')
            return True

        if now - self.avoid_start_time > self.max_bypass_time:
            self.cancel_avoidance(f'max_bypass_time>{self.max_bypass_time:.1f}s')
            return True

        # 更新 clear_count。
        if self.obstacle_is_clear_now():
            self.clear_count += 1
        else:
            self.clear_count = 0

        if self.avoid_stage == 'PRE_STOP':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.pre_stop_time:
                self.enter_stage('TURN_PULSE')
            return True

        if self.avoid_stage == 'TURN_SETTLE':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.turn_settle_time:
                self.enter_stage('EVAL')
            return True

        if self.avoid_stage == 'FORWARD_SETTLE':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.forward_settle_time:
                self.enter_stage('EVAL')
            return True

        if self.avoid_stage == 'EVAL':
            self.publish_nav('STOP')

            if now - self.avoid_stage_start < self.eval_stop_time:
                return True

            level, has_obstacle, free_side, hint, c, l, r = self.parse_obstacle()

            if self.release_conditions_met():
                self.finish_avoidance(
                    f'clear_count={self.clear_count}/{self.clear_frames_required}, '
                    f'C={c:.2f}, min_hold and min_forward satisfied'
                )
                return True

            # 如果仍然阻塞，继续向原 free_side 转开；不要立刻交还给 AprilTag。
            if self.obstacle_is_blocking_now():
                if self.turn_pulses_done < self.max_turn_pulses:
                    self.get_logger().warn(
                        f'AVOID_STEP19 HOLD side={self.avoid_side}. '
                        f'Obstacle still blocking: level={level}, obs={has_obstacle}, '
                        f'C={c:.2f}, L={l:.2f}, R={r:.2f}, '
                        f'clear={self.clear_count}/{self.clear_frames_required}. '
                        'Continue side turn; do not release to AprilTag yet.'
                    )
                    self.enter_stage('TURN_PULSE')
                else:
                    self.cancel_avoidance(
                        f'obstacle still blocking after max_turn_pulses={self.max_turn_pulses}; '
                        f'level={level}, C={c:.2f}, L={l:.2f}, R={r:.2f}'
                    )
                return True

            # 当前已经不阻塞，但还没满足最少前进步数/clear 帧数，则前进一步保持绕障走廊。
            self.get_logger().warn(
                f'AVOID_STEP19 BYPASS_FORWARD side={self.avoid_side}. '
                f'clear={self.clear_count}/{self.clear_frames_required}, '
                f'forward={self.forward_steps_done}/{self.min_forward_steps_before_release}, '
                f'hold_time={now - self.avoid_start_time:.1f}/{self.min_bypass_hold_time:.1f}s, '
                f'C={c:.2f}, L={l:.2f}, R={r:.2f}.'
            )
            self.enter_stage('FORWARD_PULSE')
            return True

        if self.avoid_stage == 'FINAL_STOP':
            self.publish_nav('STOP')
            if now - self.avoid_stage_start >= self.final_stop_time:
                self.finish_avoidance('final stop complete')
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
                _, _, free_side, _, _, _, _ = self.parse_obstacle()
                self.get_logger().warn(f'AVOID_STEP19 READY side={free_side}. {reason}')
            else:
                self.get_logger().info(f'AVOID_STEP19 IDLE. {reason}')

        if can:
            _, _, free_side, _, _, _, _ = self.parse_obstacle()
            self.start_avoidance(free_side, reason)


def main():
    rclpy.init()
    node = ObstacleAvoidBypassHold()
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
