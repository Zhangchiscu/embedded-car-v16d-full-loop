#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
imu_stationary_node.py

Purpose:
    Convert the camera built-in IMU stream into a low-rate stationarity gate.

Input:
    /camera/gyro_accel/sample   sensor_msgs/msg/Imu

Output:
    /camera_stationary          std_msgs/msg/String, JSON payload

This node deliberately does NOT estimate pose, yaw, or displacement.  It only
answers one control question: has the camera been physically still for long
enough to trust newly sampled AprilTag/depth observations?
"""

import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class ImuStationaryNode(Node):
    def __init__(self):
        super().__init__('imu_stationary_node')

        self.declare_parameter('imu_topic', '/camera/gyro_accel/sample')
        self.declare_parameter('output_topic', '/camera_stationary')
        self.declare_parameter('window_sec', 0.50)
        self.declare_parameter('stable_hold_s', 0.50)
        self.declare_parameter('gyro_rms_th', 0.035)
        self.declare_parameter('gyro_max_th', 0.080)
        self.declare_parameter('acc_std_th', 0.040)
        self.declare_parameter('min_samples', 60)
        self.declare_parameter('publish_hz', 20.0)
        self.declare_parameter('stale_timeout_s', 0.30)

        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.window_sec = float(self.get_parameter('window_sec').value)
        self.stable_hold_s = float(self.get_parameter('stable_hold_s').value)
        self.gyro_rms_th = float(self.get_parameter('gyro_rms_th').value)
        self.gyro_max_th = float(self.get_parameter('gyro_max_th').value)
        self.acc_std_th = float(self.get_parameter('acc_std_th').value)
        self.min_samples = int(self.get_parameter('min_samples').value)
        self.publish_hz = float(self.get_parameter('publish_hz').value)
        self.stale_timeout_s = float(self.get_parameter('stale_timeout_s').value)

        self.samples = deque()
        self.stationary_since = None
        self.last_imu_wall_time = 0.0
        self.last_publish_wall_time = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=500,
        )
        self.sub = self.create_subscription(Imu, self.imu_topic, self.imu_callback, qos)
        self.pub = self.create_publisher(String, self.output_topic, 10)
        self.timer = self.create_timer(max(0.02, 1.0 / max(self.publish_hz, 1.0)), self.timer_callback)

        self.get_logger().info(
            'IMU stationary gate started: '
            f'imu_topic={self.imu_topic}, output_topic={self.output_topic}, '
            f'window_sec={self.window_sec:.2f}, stable_hold_s={self.stable_hold_s:.2f}, '
            f'gyro_rms_th={self.gyro_rms_th:.3f}, gyro_max_th={self.gyro_max_th:.3f}, '
            f'acc_std_th={self.acc_std_th:.3f}, min_samples={self.min_samples}'
        )

    def imu_callback(self, msg: Imu):
        now = time.time()

        gx = float(msg.angular_velocity.x)
        gy = float(msg.angular_velocity.y)
        gz = float(msg.angular_velocity.z)
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)

        gyro_norm = math.sqrt(gx * gx + gy * gy + gz * gz)
        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)

        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        self.samples.append({
            'wall_time': now,
            'stamp_s': stamp_s,
            'gyro_norm': gyro_norm,
            'acc_norm': acc_norm,
            'gx': gx,
            'gy': gy,
            'gz': gz,
            'ax': ax,
            'ay': ay,
            'az': az,
        })
        self.last_imu_wall_time = now

        cutoff = now - max(self.window_sec, 0.05)
        while self.samples and float(self.samples[0]['wall_time']) < cutoff:
            self.samples.popleft()

    def compute_report(self):
        now = time.time()
        imu_age_s = now - self.last_imu_wall_time if self.last_imu_wall_time > 0 else float('inf')

        if len(self.samples) == 0:
            window_ok = False
            reason = 'no_imu_samples'
            gyro_rms = float('nan')
            gyro_max = float('nan')
            acc_std = float('nan')
            acc_mean = float('nan')
        else:
            gyro_values = np.array([float(s['gyro_norm']) for s in self.samples], dtype=float)
            acc_values = np.array([float(s['acc_norm']) for s in self.samples], dtype=float)
            gyro_rms = float(math.sqrt(float(np.mean(gyro_values * gyro_values))))
            gyro_max = float(np.max(gyro_values))
            acc_std = float(np.std(acc_values))
            acc_mean = float(np.mean(acc_values))

            if imu_age_s > self.stale_timeout_s:
                window_ok = False
                reason = 'imu_stale'
            elif len(self.samples) < self.min_samples:
                window_ok = False
                reason = f'collecting_imu_{len(self.samples)}_of_{self.min_samples}'
            elif gyro_rms >= self.gyro_rms_th:
                window_ok = False
                reason = f'gyro_rms_high_{gyro_rms:.4f}'
            elif gyro_max >= self.gyro_max_th:
                window_ok = False
                reason = f'gyro_max_high_{gyro_max:.4f}'
            elif acc_std >= self.acc_std_th:
                window_ok = False
                reason = f'acc_std_high_{acc_std:.4f}'
            else:
                window_ok = True
                reason = 'window_stationary'

        if window_ok:
            if self.stationary_since is None:
                self.stationary_since = now
        else:
            self.stationary_since = None

        stable_duration_s = 0.0 if self.stationary_since is None else now - self.stationary_since
        stationary = bool(window_ok and stable_duration_s >= self.stable_hold_s)
        if stationary:
            reason = 'stationary'
        elif window_ok:
            reason = f'holding_{stable_duration_s:.2f}_of_{self.stable_hold_s:.2f}'

        report = {
            'stationary': bool(stationary),
            'reason': str(reason),
            'window_stationary': bool(window_ok),
            'stable_duration_s': float(stable_duration_s),
            'imu_age_s': float(imu_age_s),
            'samples': int(len(self.samples)),
            'window_sec': float(self.window_sec),
            'stable_hold_s': float(self.stable_hold_s),
            'gyro_rms': float(gyro_rms),
            'gyro_max': float(gyro_max),
            'acc_norm_std': float(acc_std),
            'acc_norm_mean': float(acc_mean),
            'thresholds': {
                'gyro_rms_th': float(self.gyro_rms_th),
                'gyro_max_th': float(self.gyro_max_th),
                'acc_std_th': float(self.acc_std_th),
                'min_samples': int(self.min_samples),
                'stale_timeout_s': float(self.stale_timeout_s),
            },
            'wall_time': float(now),
        }
        return report

    def timer_callback(self):
        report = self.compute_report()
        msg = String()
        msg.data = json.dumps(report, ensure_ascii=False, separators=(',', ':'))
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuStationaryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
