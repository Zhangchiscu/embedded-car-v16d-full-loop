#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
sync_camera_info_to_image.py

【功能】

解决 apriltag_ros 报错：

    Topics '/camera/color/image_raw' and '/camera/color/camera_info'
    do not appear to be synchronized.

原因：

    AprilTag 节点通常需要 image_raw 和 camera_info 的 header.stamp 能匹配。
    但某些相机 wrapper 发布的 image_raw 与 camera_info 时间戳不完全一致，
    导致 AprilTag 同步器配对失败，/detections 没有输出。

本脚本做的事：

    1. 订阅 /camera/color/image_raw；
    2. 订阅 /camera/color/camera_info；
    3. 缓存最新 camera_info；
    4. 每收到一帧 image_raw，就复制一份最新 camera_info；
    5. 把 camera_info.header.stamp 改成 image_raw.header.stamp；
    6. 发布到 /camera/color/camera_info_sync。

然后启动 apriltag_ros 时，把 camera_info 重映射到：

    /camera/color/camera_info_sync

注意：

    本脚本不会修改图像内容，也不会修改相机内参。
    它只修正 camera_info 的时间戳，使 AprilTag 能正常同步。
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo


class CameraInfoSyncRelay(Node):
    def __init__(self):
        super().__init__('camera_info_sync_relay')

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('output_camera_info_topic', '/camera/color/camera_info_sync')

        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.output_topic = self.get_parameter('output_camera_info_topic').value

        self.latest_info = None
        self.pub_count = 0

        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            10,
        )

        self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10,
        )

        self.pub = self.create_publisher(CameraInfo, self.output_topic, 10)

        self.get_logger().info(
            f'CameraInfo sync relay started: '
            f'image_topic={self.image_topic}, '
            f'camera_info_topic={self.camera_info_topic}, '
            f'output={self.output_topic}'
        )

    def camera_info_callback(self, msg: CameraInfo):
        self.latest_info = msg

    def image_callback(self, img_msg: Image):
        if self.latest_info is None:
            self.get_logger().warn('No camera_info received yet.')
            return

        out = CameraInfo()
        out.header = img_msg.header
        out.height = self.latest_info.height
        out.width = self.latest_info.width
        out.distortion_model = self.latest_info.distortion_model
        out.d = list(self.latest_info.d)
        out.k = list(self.latest_info.k)
        out.r = list(self.latest_info.r)
        out.p = list(self.latest_info.p)
        out.binning_x = self.latest_info.binning_x
        out.binning_y = self.latest_info.binning_y
        out.roi = self.latest_info.roi

        self.pub.publish(out)
        self.pub_count += 1

        if self.pub_count % 30 == 0:
            self.get_logger().info(
                f'Published synced camera_info count={self.pub_count}, '
                f'stamp={out.header.stamp.sec}.{out.header.stamp.nanosec:09d}, '
                f'frame_id={out.header.frame_id}'
            )


def main():
    rclpy.init()
    node = CameraInfoSyncRelay()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
