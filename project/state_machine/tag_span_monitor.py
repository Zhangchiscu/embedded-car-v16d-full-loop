#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
tag_span_monitor.py

功能：
1. 订阅 /detections；
2. 实时计算 AprilTag 的 span_x、span_y；
3. 输出 centre.x、centre.y、span_x、decision_margin 等原始标定数据；
4. 输出 ex_from_image_center = cx - image_center_x；
5. 采集指定数量的有效检测数据后自动停止；
6. 自动计算平均值、中位数、最小值、最大值；
7. 可选保存 CSV，方便做距离-像素宽度标定和左相机动态中心拟合。

重要说明：
本程序用于“标定阶段”，不要使用旧状态机公式：
    target_center_x = 320 + 0.23 * span_x

因为现在要重新标定这个关系，所以输出必须保持原始：
    image_center_x = 你指定的图像/车身正对参考中心
    ex_from_image_center = cx - image_center_x

后续再根据多组正对数据拟合：
    正对时 cx = b + k * span_x
"""

import os
import csv
import time
from statistics import mean, median

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray


class TagSpanMonitor(Node):
    def __init__(self):
        super().__init__('tag_span_monitor')

        # ===== 参数 =====
        self.declare_parameter('target_id', 2)
        self.declare_parameter('distance_cm', -1.0)

        # 图像宽度与参考中心
        # 如果你想用图像中心，就 image_width=640 -> image_center_x=320
        # 如果你想临时用正对中心 330，就直接传 -p image_center_x:=330.0
        self.declare_parameter('image_width', 640.0)
        self.declare_parameter('image_center_x', -1.0)

        # 采样数量：默认采集 100 组有效检测数据后自动停止
        self.declare_parameter('sample_count', 100)

        # 打印间隔，避免刷屏太快
        self.declare_parameter('print_interval', 0.5)

        # 是否要求 hamming=0 才计入样本
        self.declare_parameter('require_hamming_zero', True)

        # 最小 decision_margin；默认 0，不过滤
        self.declare_parameter('min_margin', 0.0)

        # 是否保存 CSV
        self.declare_parameter('save_csv', False)
        self.declare_parameter(
            'csv_path',
            '/home/sunrise/project/state_machine/tag_calibration_raw.csv'
        )

        self.target_id = int(self.get_parameter('target_id').value)
        self.distance_cm = float(self.get_parameter('distance_cm').value)

        self.image_width = float(self.get_parameter('image_width').value)
        image_center_param = float(self.get_parameter('image_center_x').value)

        if image_center_param >= 0:
            self.image_center_x = image_center_param
        else:
            self.image_center_x = self.image_width / 2.0

        self.sample_count = int(self.get_parameter('sample_count').value)
        self.print_interval = float(self.get_parameter('print_interval').value)

        self.require_hamming_zero = bool(self.get_parameter('require_hamming_zero').value)
        self.min_margin = float(self.get_parameter('min_margin').value)

        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_path = str(self.get_parameter('csv_path').value)

        self.last_print_time = 0.0
        self.samples = []
        self.finished = False

        self.sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.det_callback,
            10
        )

        if self.save_csv:
            self.init_csv()

        self.get_logger().info(
            f'TagSpanMonitor started. target_id={self.target_id}, '
            f'distance_cm={self.distance_cm}, '
            f'image_width={self.image_width}, '
            f'image_center_x={self.image_center_x}, '
            f'sample_count={self.sample_count}, '
            f'require_hamming_zero={self.require_hamming_zero}, '
            f'min_margin={self.min_margin}, '
            f'save_csv={self.save_csv}, csv_path={self.csv_path}'
        )

    def init_csv(self):
        """初始化 CSV 文件。"""
        file_exists = os.path.exists(self.csv_path)

        if not file_exists:
            with open(self.csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    'timestamp',
                    'distance_cm',
                    'sample_index',
                    'tag_id',
                    'cx',
                    'cy',
                    'span_x',
                    'span_y',
                    'image_center_x',
                    'ex_from_image_center',
                    'decision_margin',
                    'hamming',
                    'x_min',
                    'x_max',
                    'y_min',
                    'y_max',
                ])

    def write_csv(self, sample):
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                sample['timestamp'],
                sample['distance_cm'],
                sample['sample_index'],
                sample['tag_id'],
                sample['cx'],
                sample['cy'],
                sample['span_x'],
                sample['span_y'],
                sample['image_center_x'],
                sample['ex_from_image_center'],
                sample['decision_margin'],
                sample['hamming'],
                sample['x_min'],
                sample['x_max'],
                sample['y_min'],
                sample['y_max'],
            ])

    def find_target_detection(self, msg: AprilTagDetectionArray):
        for d in msg.detections:
            if int(d.id) == self.target_id:
                return d
        return None

    def det_callback(self, msg: AprilTagDetectionArray):
        if self.finished:
            return

        matched = self.find_target_detection(msg)
        now = time.time()

        if matched is None:
            if now - self.last_print_time >= self.print_interval:
                self.get_logger().warn(
                    f'No target tag id={self.target_id} detected. '
                    f'Collected {len(self.samples)}/{self.sample_count}.'
                )
                self.last_print_time = now
            return

        cx = float(matched.centre.x)
        cy = float(matched.centre.y)

        xs = [float(p.x) for p in matched.corners]
        ys = [float(p.y) for p in matched.corners]

        x_min = min(xs)
        x_max = max(xs)
        y_min = min(ys)
        y_max = max(ys)

        span_x = x_max - x_min
        span_y = y_max - y_min

        ex_from_image_center = cx - self.image_center_x

        margin = float(matched.decision_margin)
        hamming = int(matched.hamming)

        # ===== 样本过滤 =====
        if self.require_hamming_zero and hamming != 0:
            if now - self.last_print_time >= self.print_interval:
                self.get_logger().warn(
                    f'Skip sample: hamming={hamming} != 0. '
                    f'Collected {len(self.samples)}/{self.sample_count}.'
                )
                self.last_print_time = now
            return

        if margin < self.min_margin:
            if now - self.last_print_time >= self.print_interval:
                self.get_logger().warn(
                    f'Skip sample: decision_margin={margin:.2f} < {self.min_margin:.2f}. '
                    f'Collected {len(self.samples)}/{self.sample_count}.'
                )
                self.last_print_time = now
            return

        sample_index = len(self.samples) + 1

        sample = {
            'timestamp': now,
            'distance_cm': self.distance_cm,
            'sample_index': sample_index,
            'tag_id': self.target_id,
            'cx': cx,
            'cy': cy,
            'span_x': span_x,
            'span_y': span_y,
            'image_center_x': self.image_center_x,
            'ex_from_image_center': ex_from_image_center,
            'decision_margin': margin,
            'hamming': hamming,
            'x_min': x_min,
            'x_max': x_max,
            'y_min': y_min,
            'y_max': y_max,
        }

        self.samples.append(sample)

        if self.save_csv:
            self.write_csv(sample)

        # ===== 实时打印：保留原功能 =====
        if now - self.last_print_time >= self.print_interval:
            print("\n" + "=" * 80)
            print(f"[TAG] id={self.target_id}, distance_cm={self.distance_cm}")
            print(f"sample={len(self.samples)}/{self.sample_count}")
            print(f"cx={cx:.2f}, cy={cy:.2f}")
            print(f"span_x={span_x:.2f} px, span_y={span_y:.2f} px")
            print(f"x_min={x_min:.2f}, x_max={x_max:.2f}")
            print(f"image_center_x={self.image_center_x:.2f}")
            print(f"ex_from_image_center={ex_from_image_center:.2f} px")
            print(f"decision_margin={margin:.2f}, hamming={hamming}")
            print("=" * 80)

            self.last_print_time = now

        # ===== 采满后输出统计并停止 =====
        if len(self.samples) >= self.sample_count:
            self.finished = True
            self.print_summary()
            rclpy.shutdown()

    def get_values(self, key):
        return [float(s[key]) for s in self.samples]

    def stat_line(self, name, key, unit=''):
        values = self.get_values(key)
        avg_v = mean(values)
        med_v = median(values)
        min_v = min(values)
        max_v = max(values)

        print(
            f"{name:<24} "
            f"avg={avg_v:>10.4f} {unit:<3} "
            f"median={med_v:>10.4f} {unit:<3} "
            f"min={min_v:>10.4f} {unit:<3} "
            f"max={max_v:>10.4f} {unit:<3}"
        )

    def print_summary(self):
        print("\n\n" + "#" * 100)
        print("# TAG CALIBRATION SUMMARY")
        print("#" * 100)
        print(f"target_id              = {self.target_id}")
        print(f"distance_cm            = {self.distance_cm}")
        print(f"sample_count           = {len(self.samples)}")
        print(f"image_width            = {self.image_width}")
        print(f"image_center_x         = {self.image_center_x}")
        print(f"require_hamming_zero   = {self.require_hamming_zero}")
        print(f"min_margin             = {self.min_margin}")
        print("-" * 100)

        self.stat_line('cx', 'cx', 'px')
        self.stat_line('cy', 'cy', 'px')
        self.stat_line('span_x', 'span_x', 'px')
        self.stat_line('span_y', 'span_y', 'px')
        self.stat_line('ex_from_image_center', 'ex_from_image_center', 'px')
        self.stat_line('decision_margin', 'decision_margin', '')
        self.stat_line('x_min', 'x_min', 'px')
        self.stat_line('x_max', 'x_max', 'px')
        self.stat_line('y_min', 'y_min', 'px')
        self.stat_line('y_max', 'y_max', 'px')

        hamming_values = [int(s['hamming']) for s in self.samples]
        print(f"{'hamming':<24} unique={sorted(set(hamming_values))}")

        print("-" * 100)
        print("给状态机标定时，优先使用下面这几个平均值：")
        print(f"distance_cm            = {self.distance_cm:.2f}")
        print(f"avg_cx                 = {mean(self.get_values('cx')):.4f}")
        print(f"avg_span_x             = {mean(self.get_values('span_x')):.4f}")
        print(f"avg_ex_from_center     = {mean(self.get_values('ex_from_image_center')):.4f}")
        print(f"avg_decision_margin    = {mean(self.get_values('decision_margin')):.4f}")
        print("-" * 100)
        print("CSV 保存路径：")
        print(self.csv_path if self.save_csv else "未开启 save_csv")
        print("#" * 100 + "\n")


def main(args=None):
    rclpy.init(args=args)
    node = TagSpanMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("\n[INFO] 手动中断。")

        if len(node.samples) > 0:
            print("[INFO] 当前已有样本，输出临时统计结果：")
            node.print_summary()

    finally:
        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()