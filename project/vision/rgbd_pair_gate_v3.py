#!/usr/bin/env python3
import copy
import json
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String


def stamp_to_s(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class RGBDPairGate(Node):
    """
    v3 global closest pair gate.

    核心变化：
    v2 只用 latest color 找 depth，容易错过延迟到达的 depth。
    v3 在 color/depth buffer 中搜索真实 stamp 最接近的一对。
    """

    def __init__(self):
        super().__init__('rgbd_pair_gate_node')

        self.declare_parameter('max_pair_dt_s', 0.15)
        self.declare_parameter('max_recv_age_s', 1.20)
        self.declare_parameter('max_sensor_age_s', 4.00)
        self.declare_parameter('max_pub_hz', 8.0)
        self.declare_parameter('buffer_size', 80)

        self.max_pair_dt_s = float(self.get_parameter('max_pair_dt_s').value)
        self.max_recv_age_s = float(self.get_parameter('max_recv_age_s').value)
        self.max_sensor_age_s = float(self.get_parameter('max_sensor_age_s').value)
        self.max_pub_hz = float(self.get_parameter('max_pub_hz').value)
        self.min_pub_interval_s = 0.0 if self.max_pub_hz <= 0.0 else 1.0 / self.max_pub_hz
        self.buffer_size = int(self.get_parameter('buffer_size').value)

        self.color_buf = deque(maxlen=self.buffer_size)
        self.depth_buf = deque(maxlen=self.buffer_size)
        self.latest_info = None

        self.last_pub_wall_s = 0.0
        self.last_pub_pair_stamp_s = None

        self.count_color = 0
        self.count_depth = 0
        self.count_pub = 0
        self.count_drop_no_pair = 0
        self.count_drop_recv_old = 0
        self.count_drop_sensor_old = 0
        self.count_prune = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Image, '/camera/color/image_raw', self.color_cb, qos)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.info_cb, qos)
        self.create_subscription(Image, '/camera/depth/image_raw', self.depth_cb, qos)

        self.color_pub = self.create_publisher(Image, '/camera/rgbd_pair/color/image_raw', qos)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/rgbd_pair/color/camera_info', qos)
        self.depth_pub = self.create_publisher(Image, '/camera/rgbd_pair/depth/image_raw', qos)
        self.status_pub = self.create_publisher(String, '/camera/rgbd_pair/status', 10)

        self.timer = self.create_timer(0.02, self.try_publish_pair)

        self.get_logger().info(
            f'RGBD pair gate v3 global started: '
            f'max_pair_dt={self.max_pair_dt_s:.3f}s, '
            f'max_recv_age={self.max_recv_age_s:.3f}s, '
            f'max_sensor_age={self.max_sensor_age_s:.3f}s, '
            f'max_pub_hz={self.max_pub_hz:.1f}, '
            f'buffer_size={self.buffer_size}'
        )

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def info_cb(self, msg):
        self.latest_info = msg

    def color_cb(self, msg):
        now = self.now_s()
        self.count_color += 1
        self.color_buf.append({
            'msg': msg,
            'stamp_s': stamp_to_s(msg.header.stamp),
            'recv_s': now,
        })

    def depth_cb(self, msg):
        now = self.now_s()
        self.count_depth += 1
        self.depth_buf.append({
            'msg': msg,
            'stamp_s': stamp_to_s(msg.header.stamp),
            'recv_s': now,
        })

    def publish_status(self, data):
        m = String()
        m.data = json.dumps(data, ensure_ascii=False)
        self.status_pub.publish(m)

    def make_paired_depth(self, depth_msg, pair_stamp):
        out = Image()
        out.header = copy.deepcopy(depth_msg.header)
        out.header.stamp = pair_stamp
        out.height = depth_msg.height
        out.width = depth_msg.width
        out.encoding = depth_msg.encoding
        out.is_bigendian = depth_msg.is_bigendian
        out.step = depth_msg.step
        out.data = depth_msg.data
        return out

    def prune_old(self, now_s):
        # 只按接收时间剪枝，避免队列无限保留旧帧。
        changed = False
        while self.color_buf and now_s - self.color_buf[0]['recv_s'] > self.max_recv_age_s:
            self.color_buf.popleft()
            self.count_prune += 1
            changed = True
        while self.depth_buf and now_s - self.depth_buf[0]['recv_s'] > self.max_recv_age_s:
            self.depth_buf.popleft()
            self.count_prune += 1
            changed = True
        return changed

    def find_best_global_pair(self, now_s):
        best = None
        best_dt = None

        for ci, c in enumerate(self.color_buf):
            c_recv_age = now_s - c['recv_s']
            c_sensor_age = now_s - c['stamp_s']

            if c_recv_age < -0.5 or c_recv_age > self.max_recv_age_s:
                continue
            if c_sensor_age < -0.5 or c_sensor_age > self.max_sensor_age_s:
                continue

            for di, d in enumerate(self.depth_buf):
                d_recv_age = now_s - d['recv_s']
                d_sensor_age = now_s - d['stamp_s']

                if d_recv_age < -0.5 or d_recv_age > self.max_recv_age_s:
                    continue
                if d_sensor_age < -0.5 or d_sensor_age > self.max_sensor_age_s:
                    continue

                dt = abs(c['stamp_s'] - d['stamp_s'])
                if best_dt is None or dt < best_dt:
                    best_dt = dt
                    best = (ci, di, c, d, dt)

        return best

    def remove_used_and_older(self, color_stamp_s, depth_stamp_s):
        # 删除已经用过及更早的 color/depth，避免重复配同一帧。
        while self.color_buf and self.color_buf[0]['stamp_s'] <= color_stamp_s + 1e-9:
            self.color_buf.popleft()
        while self.depth_buf and self.depth_buf[0]['stamp_s'] <= depth_stamp_s + 1e-9:
            self.depth_buf.popleft()

    def try_publish_pair(self):
        if self.latest_info is None:
            return
        if not self.color_buf or not self.depth_buf:
            return

        wall_now = time.time()
        if self.min_pub_interval_s > 0.0 and wall_now - self.last_pub_wall_s < self.min_pub_interval_s:
            return

        now_s = self.now_s()
        self.prune_old(now_s)

        if not self.color_buf or not self.depth_buf:
            return

        best = self.find_best_global_pair(now_s)

        if best is None:
            self.count_drop_recv_old += 1
            self.publish_status({
                'ok': False,
                'reason': 'no_candidate_after_age_gate',
                'count_color': self.count_color,
                'count_depth': self.count_depth,
                'color_buf_len': len(self.color_buf),
                'depth_buf_len': len(self.depth_buf),
                'count_pub': self.count_pub,
                'count_drop_no_pair': self.count_drop_no_pair,
                'count_drop_recv_old': self.count_drop_recv_old,
                'count_drop_sensor_old': self.count_drop_sensor_old,
                'count_prune': self.count_prune,
                'stamp_now_s': now_s,
            })
            return

        ci, di, c, d, pair_dt = best

        if pair_dt > self.max_pair_dt_s:
            self.count_drop_no_pair += 1
            self.publish_status({
                'ok': False,
                'reason': 'no_depth_pair',
                'best_pair_dt_s': pair_dt,
                'max_pair_dt_s': self.max_pair_dt_s,
                'best_color_stamp_s': c['stamp_s'],
                'best_depth_stamp_s': d['stamp_s'],
                'best_color_recv_age_s': now_s - c['recv_s'],
                'best_depth_recv_age_s': now_s - d['recv_s'],
                'best_color_sensor_age_s': now_s - c['stamp_s'],
                'best_depth_sensor_age_s': now_s - d['stamp_s'],
                'count_color': self.count_color,
                'count_depth': self.count_depth,
                'color_buf_len': len(self.color_buf),
                'depth_buf_len': len(self.depth_buf),
                'count_pub': self.count_pub,
                'count_drop_no_pair': self.count_drop_no_pair,
                'count_drop_recv_old': self.count_drop_recv_old,
                'count_drop_sensor_old': self.count_drop_sensor_old,
                'count_prune': self.count_prune,
                'stamp_now_s': now_s,
            })
            return

        color = c['msg']
        depth = d['msg']

        if self.last_pub_pair_stamp_s is not None and abs(c['stamp_s'] - self.last_pub_pair_stamp_s) < 1e-9:
            return

        paired_depth = self.make_paired_depth(depth, color.header.stamp)

        paired_info = copy.deepcopy(self.latest_info)
        paired_info.header = color.header

        self.color_pub.publish(color)
        self.info_pub.publish(paired_info)
        self.depth_pub.publish(paired_depth)

        self.last_pub_wall_s = wall_now
        self.last_pub_pair_stamp_s = c['stamp_s']
        self.count_pub += 1

        self.publish_status({
            'ok': True,
            'reason': 'paired',
            'color_stamp_s': c['stamp_s'],
            'depth_original_stamp_s': d['stamp_s'],
            'published_pair_stamp_s': c['stamp_s'],
            'pair_dt_s': pair_dt,
            'color_recv_age_s': now_s - c['recv_s'],
            'depth_recv_age_s': now_s - d['recv_s'],
            'color_sensor_age_s': now_s - c['stamp_s'],
            'depth_sensor_age_s': now_s - d['stamp_s'],
            'count_color': self.count_color,
            'count_depth': self.count_depth,
            'color_buf_len': len(self.color_buf),
            'depth_buf_len': len(self.depth_buf),
            'count_pub': self.count_pub,
            'count_drop_no_pair': self.count_drop_no_pair,
            'count_drop_recv_old': self.count_drop_recv_old,
            'count_drop_sensor_old': self.count_drop_sensor_old,
            'count_prune': self.count_prune,
            'stamp_now_s': now_s,
        })

        self.remove_used_and_older(c['stamp_s'], d['stamp_s'])

        if self.count_pub % 30 == 0:
            self.get_logger().info(
                f'paired #{self.count_pub}: pair_dt={pair_dt:.4f}s, '
                f'color_recv_age={now_s - c["recv_s"]:.3f}s, '
                f'depth_recv_age={now_s - d["recv_s"]:.3f}s, '
                f'color_sensor_age={now_s - c["stamp_s"]:.3f}s, '
                f'depth_sensor_age={now_s - d["stamp_s"]:.3f}s'
            )


def main():
    rclpy.init()
    node = RGBDPairGate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
