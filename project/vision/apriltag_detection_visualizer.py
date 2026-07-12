#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from apriltag_msgs.msg import AprilTagDetectionArray


class AprilTagDetectionVisualizer(Node):
    def __init__(self):
        super().__init__("apriltag_detection_visualizer")

        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_detections = []

        self.image_topic = "/camera/color/image_raw"
        self.detection_topic = "/detections"

        self.save_dir = "/home/sunrise/project/screenshots"
        os.makedirs(self.save_dir, exist_ok=True)

        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.det_sub = self.create_subscription(
            AprilTagDetectionArray,
            self.detection_topic,
            self.detection_callback,
            10
        )

        self.vis_pub = self.create_publisher(
            Image,
            "/apriltag_detection_vis",
            10
        )

        self.timer = self.create_timer(0.05, self.publish_visualization)

        self.get_logger().info("AprilTag visualizer started.")
        self.get_logger().info("Input image: /camera/color/image_raw")
        self.get_logger().info("Input detections: /detections")
        self.get_logger().info("Output image: /apriltag_detection_vis")
        self.get_logger().info("Saved image: /home/sunrise/project/screenshots/apriltag_detection_result.png")

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"Image convert failed: {e}")

    def detection_callback(self, msg):
        self.latest_detections = msg.detections

    def publish_visualization(self):
        if self.latest_image is None:
            return

        frame = self.latest_image.copy()

        for det in self.latest_detections:
            tag_id = det.id

            if hasattr(det, "corners") and len(det.corners) >= 4:
                pts = []
                for p in det.corners[:4]:
                    pts.append((int(p.x), int(p.y)))

                # 画 AprilTag 四边形边框
                for i in range(4):
                    cv2.line(frame, pts[i], pts[(i + 1) % 4], (0, 255, 0), 2)

                # 画四个角点
                for p in pts:
                    cv2.circle(frame, p, 4, (0, 0, 255), -1)

                # 标注 ID
                x0, y0 = pts[0]
                cv2.putText(
                    frame,
                    f"ID: {tag_id}",
                    (x0, max(y0 - 10, 25)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2
                )

            elif hasattr(det, "centre"):
                cx = int(det.centre.x)
                cy = int(det.centre.y)

                cv2.circle(frame, (cx, cy), 8, (0, 0, 255), -1)
                cv2.putText(
                    frame,
                    f"ID: {tag_id}",
                    (cx + 10, cy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2
                )

        cv2.putText(
            frame,
            "AprilTag Detection Result",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (255, 255, 255),
            2
        )

        vis_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        self.vis_pub.publish(vis_msg)

        if len(self.latest_detections) > 0:
            save_path = os.path.join(self.save_dir, "apriltag_detection_result.png")
            cv2.imwrite(save_path, frame)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetectionVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
