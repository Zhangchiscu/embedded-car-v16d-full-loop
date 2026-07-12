#!/usr/bin/env python3
import copy
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo

class SyncImageAndCameraInfo(Node):
    def __init__(self):
        super().__init__('sync_image_and_camera_info')
        self.latest_info = None
        self.count = 0

        self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.info_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_cb,
            qos_profile_sensor_data,
        )

        self.image_pub = self.create_publisher(
            Image,
            '/camera/color_sync/image_raw',
            qos_profile_sensor_data,
        )
        self.info_pub = self.create_publisher(
            CameraInfo,
            '/camera/color_sync/camera_info',
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'Publishing paired /camera/color_sync/image_raw + /camera/color_sync/camera_info'
        )

    def info_cb(self, msg):
        self.latest_info = msg

    def image_cb(self, img):
        if self.latest_info is None:
            return

        info = copy.deepcopy(self.latest_info)
        info.header = img.header

        self.image_pub.publish(img)
        self.info_pub.publish(info)

        self.count += 1
        if self.count % 30 == 0:
            self.get_logger().info(
                f'Published paired image/info count={self.count}, stamp={img.header.stamp.sec}.{img.header.stamp.nanosec:09d}'
            )

def main():
    rclpy.init()
    node = SyncImageAndCameraInfo()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
