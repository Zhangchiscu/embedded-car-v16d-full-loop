#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
fixed_bypass_macro_step20_split_turn.py

Step20B：固定宏动作绕障原语测试——第一段转向角与第二段回正角分开设置。

解决的问题：
  原 fixed_bypass_macro_step20.py 中 first turn 和 second turn 共用 target_deg。
  如果“第一次转向基本合适，但回正到前进方向的角度偏大”，就无法单独修第二次转向。

左绕：
  STOP
  IMU 左转 first_target_deg
  FORWARD_STEP × lateral_steps
  IMU 右转 second_target_deg
  FORWARD_STEP × pass_steps
  STOP

右绕：
  STOP
  IMU 右转 first_target_deg
  FORWARD_STEP × lateral_steps
  IMU 左转 second_target_deg
  FORWARD_STEP × pass_steps
  STOP

注意：
  该脚本会直接发布 /nav_cmd。
  测试时必须有人看车。
"""

import math
import statistics
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu


class FixedBypassMacroSplitTurn(Node):
    def __init__(self):
        super().__init__('fixed_bypass_macro_step20_split_turn')

        self.declare_parameter('side', 'LEFT')               # LEFT / RIGHT
        self.declare_parameter('first_target_deg', 60.0)     # 第一次转向
        self.declare_parameter('second_target_deg', 54.0)    # 第二次回正
        self.declare_parameter('gyro_axis', 'y')
        self.declare_parameter('calib_sec', 2.0)
        self.declare_parameter('max_turn_sec', 6.0)

        self.declare_parameter('lateral_steps', 2)
        self.declare_parameter('pass_steps', 5)
        self.declare_parameter('forward_step_wait', 1.05)

        self.declare_parameter('burst_count', 1)
        self.declare_parameter('burst_interval', 0.035)
        self.declare_parameter('turn_cmd_interval', 0.12)

        self.side = str(self.get_parameter('side').value).upper()
        self.first_target_deg = abs(float(self.get_parameter('first_target_deg').value))
        self.second_target_deg = abs(float(self.get_parameter('second_target_deg').value))
        self.gyro_axis = str(self.get_parameter('gyro_axis').value).lower()
        self.calib_sec = float(self.get_parameter('calib_sec').value)
        self.max_turn_sec = float(self.get_parameter('max_turn_sec').value)

        self.lateral_steps = int(self.get_parameter('lateral_steps').value)
        self.pass_steps = int(self.get_parameter('pass_steps').value)
        self.forward_step_wait = float(self.get_parameter('forward_step_wait').value)

        self.burst_count = int(self.get_parameter('burst_count').value)
        self.burst_interval = float(self.get_parameter('burst_interval').value)
        self.turn_cmd_interval = float(self.get_parameter('turn_cmd_interval').value)

        if self.side not in ['LEFT', 'RIGHT']:
            raise ValueError('side must be LEFT or RIGHT')
        if self.gyro_axis not in ['x', 'y', 'z']:
            raise ValueError('gyro_axis must be x, y, or z')

        self.nav_pub = self.create_publisher(String, '/nav_cmd', 10)
        self.imu_sub = self.create_subscription(
            Imu,
            '/camera/gyro_accel/sample',
            self.on_imu,
            50
        )

        self.latest_w = None
        self.last_imu_t = None
        self.bias = 0.0
        self.angle_rad = 0.0
        self.integrating = False

        self.get_logger().warn(
            f'Step20B split-turn macro ready. side={self.side}, '
            f'first={self.first_target_deg:.1f}deg, '
            f'second={self.second_target_deg:.1f}deg, '
            f'lateral_steps={self.lateral_steps}, pass_steps={self.pass_steps}, '
            f'forward_wait={self.forward_step_wait:.2f}. '
            f'This node WILL publish /nav_cmd.'
        )

    def on_imu(self, msg: Imu):
        if self.gyro_axis == 'x':
            w = float(msg.angular_velocity.x)
        elif self.gyro_axis == 'y':
            w = float(msg.angular_velocity.y)
        else:
            w = float(msg.angular_velocity.z)

        now = time.time()
        self.latest_w = w

        if self.integrating:
            if self.last_imu_t is not None:
                dt = now - self.last_imu_t
                if 0.0 < dt < 0.2:
                    self.angle_rad += (w - self.bias) * dt
            self.last_imu_t = now

    def publish_nav(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.nav_pub.publish(msg)

    def publish_burst(self, cmd: str):
        count = max(1, self.burst_count)
        for i in range(count):
            self.publish_nav(cmd)
            if i < count - 1 and self.burst_interval > 0:
                time.sleep(self.burst_interval)

    def wait_spin(self, duration_sec: float):
        end_t = time.time() + duration_sec
        while rclpy.ok() and time.time() < end_t:
            rclpy.spin_once(self, timeout_sec=0.02)

    def calibrate_gyro(self):
        self.get_logger().info(
            f'Calibrating gyro bias for {self.calib_sec:.1f}s. Keep car still.'
        )
        values = []
        end_t = time.time() + self.calib_sec
        while rclpy.ok() and time.time() < end_t:
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.latest_w is not None:
                values.append(self.latest_w)

        if len(values) < 10:
            self.get_logger().warn(
                f'Too few IMU samples during calibration: {len(values)}. Use bias=0.'
            )
            self.bias = 0.0
        else:
            self.bias = statistics.median(values)

        self.get_logger().info(
            f'Gyro bias calibrated: axis={self.gyro_axis}, '
            f'bias={self.bias:.6f} rad/s, samples={len(values)}'
        )

    def reset_angle(self):
        self.angle_rad = 0.0
        self.last_imu_t = None

    def current_angle_deg(self):
        return math.degrees(self.angle_rad)

    def turn_imu(self, direction: str, target_deg: float, label: str):
        direction = direction.upper()
        cmd = 'SEARCH_LEFT' if direction == 'LEFT' else 'SEARCH_RIGHT'

        self.get_logger().warn(
            f'{label}: TURN_{direction}_IMU start: cmd={cmd}, '
            f'target_abs={target_deg:.1f}deg'
        )

        self.publish_burst('STOP')
        self.wait_spin(0.25)

        self.reset_angle()
        self.integrating = True
        self.last_imu_t = None

        start_t = time.time()
        last_cmd_t = 0.0
        last_log_t = 0.0

        try:
            while rclpy.ok():
                now = time.time()
                elapsed = now - start_t
                angle = self.current_angle_deg()

                if abs(angle) >= target_deg:
                    self.get_logger().warn(
                        f'{label}: TURN_{direction}_IMU target reached: '
                        f'angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    break

                if elapsed > self.max_turn_sec:
                    self.get_logger().warn(
                        f'{label}: TURN_{direction}_IMU timeout: '
                        f'angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    break

                if now - last_cmd_t >= self.turn_cmd_interval:
                    self.publish_nav(cmd)
                    last_cmd_t = now

                if now - last_log_t >= 0.35:
                    self.get_logger().info(
                        f'{label}: TURN_{direction}_IMU running: '
                        f'angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    last_log_t = now

                rclpy.spin_once(self, timeout_sec=0.02)
        finally:
            self.integrating = False
            self.publish_burst('STOP')
            self.wait_spin(0.35)

        self.get_logger().warn(
            f'{label}: TURN_{direction}_IMU done. '
            f'final_angle={self.current_angle_deg():.1f}deg'
        )

    def forward_steps(self, n: int, label: str):
        self.get_logger().warn(f'{label}: FORWARD_STEP x {n}')
        for i in range(max(0, n)):
            if not rclpy.ok():
                break
            self.get_logger().warn(f'{label}: step {i+1}/{n}')
            self.publish_burst('FORWARD_STEP')
            self.wait_spin(self.forward_step_wait)
            self.publish_burst('STOP')
            self.wait_spin(0.18)

    def run_macro(self):
        self.get_logger().warn('Macro will start in 2s. Keep emergency stop ready.')
        self.publish_burst('STOP')
        self.wait_spin(2.0)

        self.calibrate_gyro()

        self.publish_burst('STOP')
        self.wait_spin(0.5)

        if self.side == 'LEFT':
            first_turn = 'LEFT'
            second_turn = 'RIGHT'
        else:
            first_turn = 'RIGHT'
            second_turn = 'LEFT'

        self.get_logger().warn(
            f'FIXED_BYPASS_SPLIT START side={self.side}: '
            f'turn {first_turn} {self.first_target_deg:.1f}deg '
            f'-> lateral forward '
            f'-> turn {second_turn} {self.second_target_deg:.1f}deg '
            f'-> pass forward.'
        )

        self.turn_imu(first_turn, self.first_target_deg, 'FIRST_TURN')
        self.forward_steps(self.lateral_steps, 'LATERAL_MOVE')
        self.turn_imu(second_turn, self.second_target_deg, 'SECOND_TURN')
        self.forward_steps(self.pass_steps, 'PASS_OBSTACLE')

        self.publish_burst('STOP')
        self.wait_spin(0.5)

        self.get_logger().warn('FIXED_BYPASS_SPLIT DONE.')


def main():
    rclpy.init()
    node = FixedBypassMacroSplitTurn()
    try:
        node.run_macro()
    except KeyboardInterrupt:
        node.get_logger().warn('KeyboardInterrupt: publish STOP.')
        node.publish_burst('STOP')
    finally:
        node.publish_burst('STOP')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
