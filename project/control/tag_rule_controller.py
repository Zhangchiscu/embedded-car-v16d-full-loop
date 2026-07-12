#control：   新建文件【nano ~/project/control/tag_rule_controller.py】
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
4/15 第一版规则控制
功能：
1. 订阅 /detections
2. 读取 AprilTag 的 id、centre.x、decision_margin
3. 按规则输出 LEFT / RIGHT / FORWARD / STOP
4. 发布到 /vision_cmd，供后续底盘节点订阅
5. 同时打印日志，便于联调

对应规则：
- 偏左 -> LEFT
- 偏右 -> RIGHT
- 居中 -> FORWARD
- 未识别 -> STOP
"""

import time
from typing import Optional, Dict, Any

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String


class TagRuleController(Node):
    def __init__(self):
        super().__init__('tag_rule_controller')

        # ===== 可调参数 =====
        self.declare_parameter('image_width', 640)
        self.declare_parameter('target_id', -1)         # -1 表示不限定 ID，看到谁就跟谁
        self.declare_parameter('deadband_px', 30)       # 居中死区
        self.declare_parameter('lost_timeout', 0.30)    # 超过这个时间没看到标签，就 STOP
        self.declare_parameter('min_margin', 20.0)      # decision_margin 太低则忽略

        self.image_width = int(self.get_parameter('image_width').value)
        self.target_id = int(self.get_parameter('target_id').value)
        self.deadband_px = float(self.get_parameter('deadband_px').value)
        self.lost_timeout = float(self.get_parameter('lost_timeout').value)
        self.min_margin = float(self.get_parameter('min_margin').value)

        self.image_center_x = self.image_width / 2.0

        # 最近一次有效检测
        self.last_seen_time = 0.0
        self.last_det: Optional[Dict[str, Any]] = None

        # 订阅原始检测
        self.det_sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.det_callback,
            10
        )

        # 发布规则控制命令
        self.cmd_pub = self.create_publisher(String, '/vision_cmd', 10)

        # 定时器：10 Hz 输出控制
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('TagRuleController started.')
        self.get_logger().info(
            f'image_width={self.image_width}, center_x={self.image_center_x}, '
            f'target_id={self.target_id}, deadband_px={self.deadband_px}, '
            f'lost_timeout={self.lost_timeout}, min_margin={self.min_margin}'
        )

    def det_callback(self, msg: AprilTagDetectionArray):
        """
        从 /detections 中选出当前目标标签。
        若 target_id = -1，则取第一个检测结果。
        若 target_id >= 0，则只取匹配 ID 的那个标签。
        """
        chosen = None

        if len(msg.detections) == 0:
            return

        if self.target_id < 0:
            chosen = msg.detections[0]
        else:
            for d in msg.detections:
                if d.id == self.target_id:
                    chosen = d
                    break

        if chosen is None:
            return

        if chosen.decision_margin < self.min_margin:
            # 裕量太低，先不作为有效控制依据
            return

        cx = float(chosen.centre.x)
        cy = float(chosen.centre.y)
        ex = cx - self.image_center_x

        # 用 corners 算一个水平尺度，后面做 ALIGN/接近判据时会有用
        xs = [p.x for p in chosen.corners]
        span_x = max(xs) - min(xs)

        self.last_det = {
            'id': int(chosen.id),
            'cx': cx,
            'cy': cy,
            'ex': ex,
            'margin': float(chosen.decision_margin),
            'span_x': float(span_x),
        }
        self.last_seen_time = time.time()

    def publish_cmd(self, cmd_str: str):
        msg = String()
        msg.data = cmd_str
        self.cmd_pub.publish(msg)

    def control_loop(self):
        now = time.time()

        # 超时没看到标签 -> STOP
        if (self.last_det is None) or (now - self.last_seen_time > self.lost_timeout):
            self.publish_cmd('STOP')
            self.get_logger().info('[CTRL] cmd=STOP reason=lost_tag')
            return

        ex = self.last_det['ex']
        tag_id = self.last_det['id']
        cx = self.last_det['cx']
        cy = self.last_det['cy']
        margin = self.last_det['margin']
        span_x = self.last_det['span_x']

        # ===== 4/15 第一版规则 =====
        if ex < -self.deadband_px:
            cmd = 'LEFT'
        elif ex > self.deadband_px:
            cmd = 'RIGHT'
        else:
            cmd = 'FORWARD'

        self.publish_cmd(cmd)

        self.get_logger().info(
            f'[CTRL] id={tag_id} cx={cx:.2f} cy={cy:.2f} ex={ex:.2f} '
            f'margin={margin:.2f} span_x={span_x:.2f} cmd={cmd}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = TagRuleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
