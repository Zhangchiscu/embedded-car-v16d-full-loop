#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
fixed_bypass_macro_step20.py

Step20：固定宏动作绕障原语测试。

目的：
  先不接入障碍检测，不接入 AprilTag 状态机。
  单独验证一套固定绕障动作是否可靠：

  左绕：
    STOP
    IMU 左转 90°
    FORWARD_STEP × lateral_steps
    STOP
    IMU 右转 90°
    FORWARD_STEP × pass_steps
    STOP

  右绕：
    STOP
    IMU 右转 90°
    FORWARD_STEP × lateral_steps
    STOP
    IMU 左转 90°
    FORWARD_STEP × pass_steps
    STOP

边界：
  - 该脚本会直接发布 /nav_cmd
  - 必须有人看车
  - 只用于验证动作原语
  - 异常时 Ctrl+C，会发布 STOP
"""

import math
import statistics
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu


class FixedBypassMacroStep20(Node):
    def __init__(self):
        super().__init__('fixed_bypass_macro_step20')

        self.declare_parameter('side', 'LEFT')
        self.declare_parameter('target_deg', 84.0)
        self.declare_parameter('gyro_axis', 'y')
        self.declare_parameter('calib_sec', 2.0)
        self.declare_parameter('max_turn_sec', 6.0)
        self.declare_parameter('lateral_steps', 4)
        self.declare_parameter('pass_steps', 6)
        self.declare_parameter('forward_step_wait', 0.75)
        self.declare_parameter('burst_count', 3)
        self.declare_parameter('burst_interval', 0.035)
        self.declare_parameter('turn_cmd_interval', 0.12)

        self.side = str(self.get_parameter('side').value).upper()
        self.target_deg = abs(float(self.get_parameter('target_deg').value))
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
            f'Step20 fixed bypass macro ready. side={self.side}, '
            f'target_deg={self.target_deg:.1f}, lateral_steps={self.lateral_steps}, '
            f'pass_steps={self.pass_steps}. This node WILL publish /nav_cmd.'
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
            f'Gyro bias calibrated: axis={self.gyro_axis}, bias={self.bias:.6f} rad/s, samples={len(values)}'
        )

    def reset_angle(self):
        self.angle_rad = 0.0
        self.last_imu_t = None

    def current_angle_deg(self):
        return math.degrees(self.angle_rad)

    def turn_imu_90(self, direction: str):
        direction = direction.upper()
        cmd = 'SEARCH_LEFT' if direction == 'LEFT' else 'SEARCH_RIGHT'

        self.get_logger().warn(
            f'TURN_{direction}_IMU start: cmd={cmd}, target_abs={self.target_deg:.1f}deg'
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

                if abs(angle) >= self.target_deg:
                    self.get_logger().warn(
                        f'TURN_{direction}_IMU target reached: angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    break

                if elapsed > self.max_turn_sec:
                    self.get_logger().warn(
                        f'TURN_{direction}_IMU timeout: angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    break

                if now - last_cmd_t >= self.turn_cmd_interval:
                    self.publish_nav(cmd)
                    last_cmd_t = now

                if now - last_log_t >= 0.35:
                    self.get_logger().info(
                        f'TURN_{direction}_IMU running: angle={angle:.1f}deg, elapsed={elapsed:.2f}s'
                    )
                    last_log_t = now

                rclpy.spin_once(self, timeout_sec=0.02)
        finally:
            self.integrating = False
            self.publish_burst('STOP')
            self.wait_spin(0.35)

        self.get_logger().warn(
            f'TURN_{direction}_IMU done. final_angle={self.current_angle_deg():.1f}deg'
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
            f'FIXED_BYPASS_MACRO START side={self.side}: '
            f'turn {first_turn} -> lateral forward -> turn {second_turn} -> pass forward.'
        )

        self.turn_imu_90(first_turn)
        self.forward_steps(self.lateral_steps, 'LATERAL_MOVE')
        self.turn_imu_90(second_turn)
        self.forward_steps(self.pass_steps, 'PASS_OBSTACLE')

        self.publish_burst('STOP')
        self.wait_spin(0.5)

        self.get_logger().warn(
            'FIXED_BYPASS_MACRO DONE. If this path reliably bypasses the obstacle, '
            'next step is integrating it into NAV_TO_TAG -> AVOID_FIXED_BYPASS -> REACQUIRE_TARGET.'
        )


def main():
    rclpy.init()
    node = FixedBypassMacroStep20()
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
