#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
chassis_action_node_SH.py

ROS2 chassis action node.

Subscribes:
    /nav_cmd

Supported commands:
    STOP
    FORWARD
    BACKWARD
    MICRO_LEFT
    MICRO_RIGHT
    MICRO_FORWARD
    MICRO_BACKWARD
    FORWARD_STEP
    FORWARD_SLOW
    SEARCH_LEFT
    SEARCH_RIGHT

Motion functions are imported from micro_motion_module_SH.py.
"""

import time
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from chassis_common import cleanup, all_low
from forward_module import forward
from backward_module import backward

from micro_motion_module_SH import (
    micro_left,
    micro_right,
    micro_forward,
    micro_backward,
    search_left,
    search_right,
)


class ChassisActionNode(Node):
    def __init__(self):
        super().__init__('chassis_action_node')

        self.declare_parameter('cmd_topic', '/nav_cmd')
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('normal_speed', 60)
        self.declare_parameter('slow_speed', 50)
        self.declare_parameter('brake_time', 0.03)
        self.declare_parameter('micro_cooldown', 0.5)

        # OpenMV 抓取阶段专用底盘微调参数。
        # 这两个动作通过 ROS service 执行，chassis_action_node 仍是唯一 GPIO 控制者。
        self.declare_parameter('grasp_v_speed', 60)
        self.declare_parameter('grasp_v_forward_time', 0.04)
        self.declare_parameter('grasp_v_backward_time', 0.04)
        self.declare_parameter('grasp_service_wait_confirm_only', True)

        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.normal_speed = int(self.get_parameter('normal_speed').value)
        self.slow_speed = int(self.get_parameter('slow_speed').value)
        self.brake_time = float(self.get_parameter('brake_time').value)
        self.micro_cooldown = float(self.get_parameter('micro_cooldown').value)

        self.grasp_v_speed = int(self.get_parameter('grasp_v_speed').value)
        self.grasp_v_forward_time = float(self.get_parameter('grasp_v_forward_time').value)
        self.grasp_v_backward_time = float(self.get_parameter('grasp_v_backward_time').value)
        self.grasp_service_wait_confirm_only = bool(
            self.get_parameter('grasp_service_wait_confirm_only').value
        )

        self.current_cmd = 'STOP'
        self.last_cmd_time = None
        self.last_micro_time = 0.0

        self.sub = self.create_subscription(
            String,
            self.cmd_topic,
            self.cmd_callback,
            10
        )

        # 记录状态机状态。抓取专用 service 默认只允许在 WAIT_CONFIRM 执行。
        self.current_robot_state = 'UNKNOWN'
        self.robot_state_sub = self.create_subscription(
            String,
            '/robot_state',
            self.robot_state_callback,
            10,
        )

        # 抓取阶段 v 调节服务。固定参数、带应答，不再由第二个进程直接操作 GPIO。
        self.grasp_v_forward_srv = self.create_service(
            Trigger,
            '/grasp_v_forward_step',
            self.grasp_v_forward_callback,
        )
        self.grasp_v_backward_srv = self.create_service(
            Trigger,
            '/grasp_v_backward_step',
            self.grasp_v_backward_callback,
        )

        # 第三步：底盘执行层障碍物前进拦截。
        # /obstacle_state 由轻量视觉层 target_3d_monitor.py 发布。
        # 机械臂上车后，视觉避障会把机械臂/线束误判为障碍。
        # 当前比赛闭环阶段关闭底盘层避障拦截，底盘只执行 /nav_cmd。
        self.enable_obstacle_forward_guard = False
        self.current_obstacle_state = None
        self.last_obstacle_time = None
        self.obstacle_state_timeout = 0.90
        self.forward_obstacle_guard_levels = set(['WARN', 'STOP'])
        self.forward_block_cmds = set([
            'FORWARD',
            'FORWARD_STEP',
            'FORWARD_SLOW',
            'MICRO_FORWARD',
        ])
        self.last_obstacle_guard_log_time = 0.0

        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle_state',
            self.obstacle_callback,
            10
        )

        self.timer = self.create_timer(0.05, self.watchdog_loop)

        self.force_stop()

        self.get_logger().info(
            f'ChassisActionNode started. cmd_topic={self.cmd_topic}, '
            f'cmd_timeout={self.cmd_timeout}, normal_speed={self.normal_speed}, '
            f'slow_speed={self.slow_speed}, brake_time={self.brake_time}, '
            f'micro_cooldown={self.micro_cooldown}'
        )

        self.get_logger().info(
            'Imported motion functions from micro_motion_module_SH.py. '
            'SEARCH_LEFT and SEARCH_RIGHT are enabled.'
        )
        self.get_logger().info(
            'ROS grasp-v services enabled: /grasp_v_forward_step and '
            '/grasp_v_backward_step. chassis_action_node remains the only GPIO owner.'
        )

    def robot_state_callback(self, msg: String):
        self.current_robot_state = msg.data.strip().upper()

    def grasp_service_allowed(self):
        if not self.grasp_service_wait_confirm_only:
            return True, ''
        if self.current_robot_state == 'WAIT_CONFIRM':
            return True, ''
        return (
            False,
            f'grasp v service denied: robot_state={self.current_robot_state}, '
            'expected WAIT_CONFIRM',
        )

    def grasp_v_forward_callback(self, request, response):
        del request
        allowed, reason = self.grasp_service_allowed()
        if not allowed:
            self.force_stop()
            response.success = False
            response.message = reason
            self.get_logger().warn(reason)
            return response

        try:
            # 本节点使用单线程 executor。执行脉冲期间 /nav_cmd=STOP 只会排队，
            # 不会在 0.04s 动作中间抢占 GPIO；动作结束后会继续处理 STOP。
            self.force_stop()
            self.current_cmd = 'STOP'
            self.get_logger().info(
                'GRASP_V_FORWARD service: '
                f'right={self.grasp_v_speed}, left={self.grasp_v_speed}, '
                f'duration={self.grasp_v_forward_time:.3f}s'
            )
            micro_forward(
                right_speed=self.grasp_v_speed,
                left_speed=self.grasp_v_speed,
                duration=self.grasp_v_forward_time,
            )
            self.force_stop()
            self.current_cmd = 'STOP'
            response.success = True
            response.message = 'GRASP_V_FORWARD_DONE'
        except Exception as exc:
            self.force_stop()
            self.current_cmd = 'STOP'
            response.success = False
            response.message = f'GRASP_V_FORWARD_FAIL: {type(exc).__name__}: {exc}'
            self.get_logger().error(response.message)
        return response

    def grasp_v_backward_callback(self, request, response):
        del request
        allowed, reason = self.grasp_service_allowed()
        if not allowed:
            self.force_stop()
            response.success = False
            response.message = reason
            self.get_logger().warn(reason)
            return response

        try:
            self.force_stop()
            self.current_cmd = 'STOP'
            self.get_logger().info(
                'GRASP_V_BACKWARD service: '
                f'right={self.grasp_v_speed}, left={self.grasp_v_speed}, '
                f'duration={self.grasp_v_backward_time:.3f}s'
            )
            micro_backward(
                right_speed=self.grasp_v_speed,
                left_speed=self.grasp_v_speed,
                duration=self.grasp_v_backward_time,
            )
            self.force_stop()
            self.current_cmd = 'STOP'
            response.success = True
            response.message = 'GRASP_V_BACKWARD_DONE'
        except Exception as exc:
            self.force_stop()
            self.current_cmd = 'STOP'
            response.success = False
            response.message = f'GRASP_V_BACKWARD_FAIL: {type(exc).__name__}: {exc}'
            self.get_logger().error(response.message)
        return response

    def obstacle_callback(self, msg: String):
        if not getattr(self, 'enable_obstacle_forward_guard', False):
            self.current_obstacle_state = None
            self.last_obstacle_time = None
            return

        try:
            self.current_obstacle_state = json.loads(msg.data)
            self.last_obstacle_time = time.time()
        except Exception as e:
            self.get_logger().warn(f'Failed to parse /obstacle_state in chassis: {e}')

    def obstacle_state_fresh(self):
        if not getattr(self, 'enable_obstacle_forward_guard', False):
            return False
        if self.current_obstacle_state is None:
            return False
        if self.last_obstacle_time is None:
            return False
        return (time.time() - self.last_obstacle_time) <= self.obstacle_state_timeout

    def obstacle_forward_guard_active(self):
        if not getattr(self, 'enable_obstacle_forward_guard', False):
            return False

        if not self.obstacle_state_fresh():
            return False

        obs = self.current_obstacle_state or {}
        if obs.get('ok', True) is False:
            return False

        level = str(obs.get('level', 'UNKNOWN')).upper()
        has_obstacle = bool(obs.get('has_obstacle', False))
        return has_obstacle and level in self.forward_obstacle_guard_levels

    def is_forward_cmd(self, cmd: str):
        return cmd in self.forward_block_cmds

    def should_block_forward_by_obstacle(self, cmd: str):
        if not getattr(self, 'enable_obstacle_forward_guard', False):
            return False

        if not self.is_forward_cmd(cmd):
            return False
        if not self.obstacle_forward_guard_active():
            return False

        self.force_stop()
        self.current_cmd = 'STOP'

        now = time.time()
        if now - self.last_obstacle_guard_log_time >= 0.5:
            obs = self.current_obstacle_state or {}
            self.get_logger().warn(
                f'CHASSIS OBSTACLE FORWARD BLOCK: cmd={cmd} blocked. '
                f'level={obs.get("level", None)}, '
                f'C={obs.get("center_near_m", None)}m, '
                f'L={obs.get("left_near_m", None)}m, '
                f'R={obs.get("right_near_m", None)}m, '
                f'free_side={obs.get("free_side", "UNKNOWN")}. '
                f'Only forward-like commands are blocked.'
            )
            self.last_obstacle_guard_log_time = now

        return True

    def force_stop(self):
        try:
            all_low()
        except Exception as e:
            self.get_logger().warn(f'force_stop failed: {e}')

    def is_pulse_cmd(self, cmd: str) -> bool:
        return cmd in [
            'MICRO_LEFT',
            'MICRO_RIGHT',
            'MICRO_FORWARD',
            'MICRO_BACKWARD',
            'BACKWARD_STEP',
            'FORWARD_STEP',
            'SEARCH_LEFT',
            'SEARCH_RIGHT',
            'LEFT',
            'RIGHT',
            'LEFT_SLOW',
            'RIGHT_SLOW',
            'FORWARD_SLOW',
            'PIVOT_LEFT',
            'PIVOT_RIGHT',
        ]

    def is_valid_cmd(self, cmd: str) -> bool:
        return cmd in [
            'STOP',
            'FORWARD',
            'BACKWARD',
            'FORWARD_STEP',
            'FORWARD_SLOW',
            'SEARCH_LEFT',
            'SEARCH_RIGHT',
            'LEFT',
            'RIGHT',
            'LEFT_SLOW',
            'RIGHT_SLOW',
            'PIVOT_LEFT',
            'PIVOT_RIGHT',
            'MICRO_LEFT',
            'MICRO_RIGHT',
            'MICRO_FORWARD',
            'MICRO_BACKWARD',
            'BACKWARD_STEP',
        ]

    def brake_before_change(self, old_cmd: str, new_cmd: str):
        if old_cmd == 'STOP':
            return
        if new_cmd == 'STOP':
            return

        self.force_stop()
        time.sleep(self.brake_time)

    def execute_command(self, cmd: str):
        cmd = cmd.strip().upper()

        if cmd == 'STOP':
            self.force_stop()
            return

        if cmd == 'SEARCH_LEFT':
            self.get_logger().info('Execute SEARCH_LEFT motion.')
            search_left()
            return

        if cmd == 'SEARCH_RIGHT':
            self.get_logger().info('Execute SEARCH_RIGHT motion.')
            search_right()
            return

        if cmd in ['MICRO_LEFT', 'LEFT', 'LEFT_SLOW', 'PIVOT_LEFT']:
            self.get_logger().info(f'Execute MICRO_LEFT-like motion for cmd={cmd}')
            micro_left()
            return

        if cmd in ['MICRO_RIGHT', 'RIGHT', 'RIGHT_SLOW', 'PIVOT_RIGHT']:
            self.get_logger().info(f'Execute MICRO_RIGHT-like motion for cmd={cmd}')
            micro_right()
            return

        if cmd == 'MICRO_FORWARD':
            self.get_logger().info('Execute MICRO_FORWARD motion: right=50, left=60, duration=0.22')
            micro_forward(right_speed=50, left_speed=60, duration=0.22)
            return

        if cmd == 'FORWARD_STEP':
            self.get_logger().info('Execute FORWARD_STEP motion with default micro_forward parameters')
            micro_forward()
            return

        if cmd == 'FORWARD_SLOW':
            self.get_logger().info('Execute FORWARD_SLOW motion: right=50, left=60, duration=0.45')
            micro_forward(right_speed=50, left_speed=60, duration=0.45)
            return

        if cmd in ['MICRO_BACKWARD', 'BACKWARD_STEP']:
            self.get_logger().info(f'Execute MICRO_BACKWARD-like motion for cmd={cmd}')
            micro_backward()
            return

        if cmd == 'FORWARD':
            self.get_logger().info('Execute FORWARD with forward_module default compensation.')
            forward()
            return

        if cmd == 'BACKWARD':
            self.get_logger().info('Execute BACKWARD with backward_module default compensation.')
            backward()
            return

        self.get_logger().warn(f'Unknown cmd={cmd}, force STOP')
        self.force_stop()

    def cmd_callback(self, msg: String):
        cmd = msg.data.strip().upper()
        self.last_cmd_time = time.time()

        # 第三步：底盘层前进类命令硬拦截。
        # STOP、转向、后退不拦截；只拦截继续向前的命令。
        if self.should_block_forward_by_obstacle(cmd):
            return

        if not self.is_valid_cmd(cmd):
            self.get_logger().warn(f'Invalid cmd={cmd}, force STOP')
            self.force_stop()
            self.current_cmd = 'STOP'
            return

        if self.is_pulse_cmd(cmd):
            now = time.time()

            dt = now - self.last_micro_time
            if dt < self.micro_cooldown:
                self.get_logger().info(
                    f'Pulse command ignored by cooldown: cmd={cmd}, '
                    f'dt={dt:.3f}s < cooldown={self.micro_cooldown:.3f}s'
                )
                return

            self.last_micro_time = now

            if self.current_cmd != 'STOP':
                self.force_stop()
                time.sleep(self.brake_time)

            self.get_logger().info(f'Pulse command: {cmd}')
            self.execute_command(cmd)
            self.current_cmd = 'STOP'
            return

        if cmd == 'STOP':
            if self.current_cmd != 'STOP':
                self.get_logger().info(f'Command change: {self.current_cmd} -> STOP')
            self.force_stop()
            self.current_cmd = 'STOP'
            return

        if cmd == self.current_cmd:
            return

        old_cmd = self.current_cmd
        self.get_logger().info(f'Command change: {old_cmd} -> {cmd}')

        self.brake_before_change(old_cmd, cmd)
        self.execute_command(cmd)
        self.current_cmd = cmd

    def watchdog_loop(self):
        # 如果当前处于连续前进命令，且障碍物进入 WARN/STOP，底盘层兜底停车。
        # 对 pulse 型 FORWARD_STEP，主要拦截发生在 cmd_callback；
        # 这里主要用于 FORWARD 这类连续命令。
        if self.current_cmd in self.forward_block_cmds and self.obstacle_forward_guard_active():
            self.get_logger().warn('Watchdog: obstacle active while forward cmd, force STOP.')
            self.force_stop()
            self.current_cmd = 'STOP'
            return

        if self.last_cmd_time is None:
            if self.current_cmd != 'STOP':
                self.force_stop()
                self.current_cmd = 'STOP'
            return

        dt = time.time() - self.last_cmd_time

        if dt > self.cmd_timeout and self.current_cmd != 'STOP':
            self.get_logger().warn(
                f'No command for {dt:.2f}s > {self.cmd_timeout:.2f}s, force STOP'
            )
            self.force_stop()
            self.current_cmd = 'STOP'


def main(args=None):
    rclpy.init(args=args)
    node = ChassisActionNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.force_stop()
        cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
