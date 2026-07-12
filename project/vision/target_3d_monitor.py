#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
target_3d_monitor.py

【代码总体功能与作用】

本代码是 Gemini 336 / Orbbec ROS2 wrapper 相机链路下的 AprilTag 三维定位节点。

它的核心任务是：

    1. 订阅 AprilTag 检测结果 `/detections`；
    2. 订阅 Gemini 336 输出的对齐深度图 `/camera/depth/image_raw`；
    3. 订阅 Gemini 336 输出的相机内参 `/camera/depth/camera_info`；
    4. 读取 AprilTag 中心点像素坐标 u, v；
    5. 在对齐后的 depth 图中，以 u, v 为中心取一个小 ROI；
    6. 过滤无效深度值，并取 ROI 深度中位数作为 Z；
    7. 利用针孔相机模型反投影，计算目标点在相机光学坐标系下的 X / Y / Z；
    8. 根据真实深度 Z 生成距离阶段 distance_stage_by_z；
    9. 根据真实横向偏差 X 生成横向阶段 lateral_stage_by_x；
    10. 将结果以 JSON 字符串形式发布到 `/target_3d`。

【重要修改说明】

    本版本已经取消“用 AprilTag 像素宽度 span_x 粗略判断距离阶段”的主逻辑。

【当前默认距离阈值】

    本文件已经把距离阶段默认值修正为你们远近距离标定后的版本，
    因此正常运行时不再需要每次在终端手动声明：

        z_max_work_m   = 4.20
        z_approach_m   = 1.00
        z_buffer_m     = 0.55
        z_final_m      = 0.40
        z_too_close_m  = 0.32
        x_deadband_m   = 0.05

    对应阶段：

        Z > 4.20 m        → OUT_OF_RANGE
        1.00 < Z ≤ 4.20  → APPROACH
        0.55 < Z ≤ 1.00  → BUFFER
        0.40 < Z ≤ 0.55  → FINAL_ALIGN
        0.32 ≤ Z ≤ 0.40  → ARRIVED
        Z < 0.32         → TOO_CLOSE

    其中 0.32–0.40 m 是最终到达验收区，0.36–0.38 m 更适合作为理想停车中心。


    旧逻辑问题：
        span_x 依赖相机分辨率、焦距、视场角、AprilTag 尺寸、安装位置。
        旧状态机里的 span_x 阈值来自旧相机，不适合 Gemini 336。

    新逻辑：
        距离判断使用 /camera/depth/image_raw 得到的真实深度 Z；
        横向判断使用反投影得到的真实横向偏差 X；
        span_x 只保留为观测字段，不再参与距离阶段判断。

必须注意：

    本节点要求 Gemini 336 启动时已经开启 RGB-Depth 对齐：

        ros2 launch orbbec_camera gemini_330_series.launch.py \
          depth_registration:=true \
          align_target_stream:=COLOR \
          enable_point_cloud:=false \
          enable_colored_point_cloud:=false

    如果没有开启对齐，则 AprilTag 在 RGB 图中的像素坐标 u, v 不能直接拿去 depth 图中取深度。

默认订阅：

    /detections
    /camera/depth/image_raw
    /camera/depth/camera_info

默认发布：

    /target_3d，消息类型为 std_msgs/String，内容是 JSON 字符串。

Depth 数据处理规则：

    16UC1：raw depth 按毫米理解，需要 /1000.0 转成米；
    32FC1：直接按米使用。

坐标系约定：

    X：图像右侧为正；
    Y：图像下方为正；
    Z：相机正前方为正。
"""

import json
import math
import time
from collections import deque
from collections.abc import Sequence

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from apriltag_msgs.msg import AprilTagDetectionArray
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String, Int32
from cv_bridge import CvBridge


def _get_detection_id(det):
    """
    【函数作用：兼容不同版本 AprilTag 消息中的 ID 字段】

    不同版本的 apriltag_ros 中，检测结果 ID 可能是整数，也可能是列表/数组。
    本函数统一把这些形式转换为 int。
    """
    raw = getattr(det, 'id', None)
    if raw is None:
        return None

    if isinstance(raw, Sequence) and not isinstance(raw, (str, bytes)):
        if len(raw) == 0:
            return None
        raw = raw[0]

    try:
        return int(raw)
    except Exception:
        return None


def _get_detection_center(det):
    """
    【函数作用：兼容不同版本 AprilTag 消息中的中心点字段】

    不同版本中中心点可能叫 centre，也可能叫 center。
    如果没有中心点字段，则用四个角点的均值估算中心点。
    """
    if hasattr(det, 'centre'):
        return float(det.centre.x), float(det.centre.y)

    if hasattr(det, 'center'):
        return float(det.center.x), float(det.center.y)

    if hasattr(det, 'corners') and len(det.corners) > 0:
        xs = [float(p.x) for p in det.corners]
        ys = [float(p.y) for p in det.corners]
        return float(np.mean(xs)), float(np.mean(ys))


    return None


def _parse_allowed_target_ids(text):
    """
    【函数作用：解析允许跟踪的 AprilTag ID 列表】

    参数 allowed_target_ids 使用字符串形式，例如：
        "0,2"   → 只允许 ID0 和 ID2；
        ""      → 不限制。

    返回：
        set[int] 或 None。
    """
    if text is None:
        return None

    text = str(text).strip()
    if text == "":
        return None

    out = set()
    for item in text.split(","):
        item = item.strip()
        if item == "":
            continue
        try:
            out.add(int(item))
        except Exception:
            pass

    return out if out else None


class Target3DMonitor(Node):
    """
    【类作用：AprilTag 三维坐标融合节点】

    完成：

        /detections
        + /camera/depth/image_raw
        + /camera/depth/camera_info
        → /target_3d

    本节点不负责识别 AprilTag，也不负责启动相机。
    """

    def __init__(self):
        """
        【函数作用：初始化 ROS2 节点、参数、订阅者和发布者】

        本函数完成：
            1. 声明参数；
            2. 读取参数；
            3. 设置 QoS；
            4. 订阅 depth / camera_info / detections；
            5. 发布 /target_3d。
        """
        super().__init__('target_3d_monitor')

        # target_id:
        #   >= 0：只跟踪指定 ID 的 AprilTag；
        #   <  0：不限制 ID，从所有检测结果中选择 decision_margin 最大的那个。
        self.declare_parameter('target_id', 2)

        # 允许被状态机动态切换的 AprilTag ID。
        # 当前比赛流程：
        #   ID2：目标点；
        #   ID0：home / 起点。
        #
        # 如果写成空字符串 ""，表示不限制。
        self.declare_parameter('allowed_target_ids', '0,2')

        # 状态机用于动态切换 /target_3d 当前跟踪 ID 的话题。
        # main_state_target3d.py 会在：
        #   收到任务时发布目标 ID；
        #   进入 SEARCH_HOME / RETURN_HOME 前发布 home ID=0。
        self.declare_parameter('target_select_topic', '/target_3d_target_id')

        # 可选：监听 /task_target，使普通任务下发时也能自动切换为目标 ID。
        self.declare_parameter('task_target_topic', '/task_target')

        # Gemini 336 / Orbbec wrapper 默认话题.
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('output_topic', '/target_3d')

        # ROI 深度参数。
        # window_radius=12 表示以中心点为中心取 25×25 的窗口。
        # 不取单点，是为了抑制 AprilTag 黑白边缘、反光和深度洞造成的跳变。
        self.declare_parameter('window_radius', 12)
        self.declare_parameter('min_valid_pixels', 30)
        self.declare_parameter('min_valid_ratio', 0.20)
        self.declare_parameter('depth_min_m', 0.05)
        self.declare_parameter('depth_max_m', 5.00)

        # 2026-06-28 static calibration and control-quality gate.
        self.declare_parameter('nav_cmd_topic', '/nav_cmd')
        self.declare_parameter('body_x_intercept_m', 0.0296484)
        self.declare_parameter('body_x_slope', -0.0299447)
        self.declare_parameter('span_distance_scale_m_px', 78.39)
        self.declare_parameter('span_distance_offset_m', -0.0287)
        self.declare_parameter('control_min_valid_ratio', 0.50)
        self.declare_parameter('control_max_rgb_depth_dt_s', 0.15)
        # V2.1: do not use the newest depth frame blindly.  AprilTag detection is
        # delayed by the detector pipeline, so /detections.header.stamp can be
        # hundreds of ms older than the newest depth frame.  Keep a short depth
        # buffer and pick the frame closest to the detection timestamp.
        self.declare_parameter('depth_buffer_size', 45)
        self.declare_parameter('depth_match_max_dt_s', 0.080)
        self.declare_parameter('control_depth_abs_tolerance_m', 0.25)
        self.declare_parameter('control_depth_rel_tolerance', 0.15)
        self.declare_parameter('control_settle_after_motion_s', 2.00)
        self.declare_parameter('control_stable_frames', 6)
        self.declare_parameter('control_history_size', 12)
        self.declare_parameter('control_history_max_age_s', 3.00)
        self.declare_parameter('control_max_z_range_m', 0.15)
        self.declare_parameter('control_max_x_range_m', 0.10)
        self.declare_parameter('control_max_u_range_px', 30.0)

        # 2026-07-05 V2: camera IMU stationarity gate.
        # The target is still allowed to be detected and logged while the IMU is moving,
        # but control_usable must remain false until the camera is physically stable.
        self.declare_parameter('imu_gate_enable', True)
        self.declare_parameter('camera_stationary_topic', '/camera_stationary')
        self.declare_parameter('imu_stationary_timeout_s', 0.60)

        # 基于真实深度 Z 的距离阶段阈值，单位 m。
        #
        # 这些默认值已经根据你们刚完成的“远近距离标定”与停车视频判断修正：
        #
        #   Z > 4.20 m        : OUT_OF_RANGE
        #                       超过稳定深度工作上限；可以二维粗识别，但不建议信任 Z 做精细控制。
        #
        #   1.00 < Z <= 4.20 : APPROACH
        #                       正常接近区；可用 Z 做粗接近。
        #
        #   0.55 < Z <= 1.00 : BUFFER
        #                       缓冲接近区；应降低前进频率，优先修正横向 X。
        #
        #   0.40 < Z <= 0.55 : FINAL_ALIGN
        #                       最终对齐区；禁止大步 FORWARD_STEP，只允许小步 MICRO_FORWARD 和左右微调。
        #
        #   0.32 <= Z <= 0.40: ARRIVED
        #                       最终到达验收区；适合 STOP、WAIT_CONFIRM 或抓取准备。
        #
        #   Z < 0.32         : TOO_CLOSE
        #                       过近危险区；应 STOP，必要时 BACKWARD。
        #
        # 注意：
        #   0.32 m 不是主动追求的停车中心，只是过近安全下限。
        #   理想停车中心建议瞄准 0.36~0.38 m。
        #   如果后续机械臂实测最佳抓取距离变化，需要再调 z_final_m / z_too_close_m。
        self.declare_parameter('z_max_work_m', 4.20)
        self.declare_parameter('z_approach_m', 1.00)
        self.declare_parameter('z_buffer_m', 0.55)
        self.declare_parameter('z_final_m', 0.40)
        self.declare_parameter('z_too_close_m', 0.32)

        # 基于真实横向偏差 X 的横向阶段阈值，单位 m。
        # 这些默认值来自第二类“横向视野边界标定”的综合结果。
        #
        # x_deadband_m:
        #   用于 lateral_stage_by_x 的 LEFT / CENTER / RIGHT 粗分类。
        #   |X| <= 0.05 m 认为目标横向基本居中。
        #
        # arrived_x_limit_m:
        #   ARRIVED 最终到达横向验收阈值。
        #   状态机应要求 0.32<=Z<=0.40 且 |X|<=0.05，并连续多帧满足后再判到达。
        #
        # final_align_x_limit_m / buffer_x_limit_m / approach_x_limit_m / search_x_limit_m:
        #   给状态机分阶段横向修正使用。
        #   本节点只输出提示字段，不直接控制底盘。
        self.declare_parameter('x_deadband_m', 0.05)
        self.declare_parameter('arrived_x_limit_m', 0.05)
        self.declare_parameter('final_align_x_limit_m', 0.12)
        self.declare_parameter('buffer_x_limit_m', 0.25)
        self.declare_parameter('approach_x_limit_m', 0.60)
        self.declare_parameter('search_x_limit_m', 1.00)

        # 近距离 Z 已进入 ARRIVED 区但 |X| 未对齐时，建议状态机直线倒车回到该 Z 目标，
        # 再重新进入 FINAL_ALIGN 做横向微调。
        self.declare_parameter('final_align_back_target_z_m', 0.47)

        # 控制日志打印频率，避免刷屏。
        self.declare_parameter('print_interval', 0.5)

        # =========================
        # 轻量障碍物检测参数
        # 目标：在不新增独立 depth 订阅者的前提下，复用本节点已有深度图，
        # 低频发布 /obstacle_state 与 /obstacle_brief。
        # 第一阶段只发布，不控制底盘。
        # =========================
        self.declare_parameter('obstacle_enable', False)
        self.declare_parameter('obstacle_state_topic', '/obstacle_state')
        self.declare_parameter('obstacle_brief_topic', '/obstacle_brief')
        self.declare_parameter('obstacle_rate_hz', 1.5)
        self.declare_parameter('obstacle_stride', 4)
        self.declare_parameter('obstacle_min_depth_m', 0.18)
        self.declare_parameter('obstacle_max_depth_m', 3.00)
        self.declare_parameter('obstacle_stop_m', 0.55)
        self.declare_parameter('obstacle_warn_m', 0.80)
        # lower ROI 更靠近地面，容易把地面/反光误判为 WARN，因此单独设置更保守的 WARN 阈值。
        self.declare_parameter('obstacle_lower_warn_m', 0.70)
        self.declare_parameter('obstacle_lower_stop_m', 0.55)
        self.declare_parameter('obstacle_ground_suppression_enable', True)
        self.declare_parameter('obstacle_side_clear_m', 0.65)
        self.declare_parameter('obstacle_min_valid_ratio', 0.03)
        self.declare_parameter('obstacle_near_percentile', 8.0)
        self.declare_parameter('obstacle_normal_y1_ratio', 0.40)
        self.declare_parameter('obstacle_normal_y2_ratio', 0.82)
        self.declare_parameter('obstacle_lower_y1_ratio', 0.62)
        self.declare_parameter('obstacle_lower_y2_ratio', 0.94)
        self.declare_parameter('obstacle_left_x1_ratio', 0.18)
        self.declare_parameter('obstacle_left_x2_ratio', 0.40)
        self.declare_parameter('obstacle_center_x1_ratio', 0.36)
        self.declare_parameter('obstacle_center_x2_ratio', 0.64)
        self.declare_parameter('obstacle_right_x1_ratio', 0.60)
        self.declare_parameter('obstacle_right_x2_ratio', 0.82)

        # 目标区域排除：接近 AprilTag 目标本体时，不把目标板/支架/底座当普通障碍物。
        # 只在当前目标可见、且 target_3d 的 Z 小于阈值时启用。
        self.declare_parameter('obstacle_target_exclusion_enable', True)
        self.declare_parameter('obstacle_target_exclusion_z_m', 1.20)
        self.declare_parameter('obstacle_target_exclusion_timeout_s', 1.00)
        self.declare_parameter('obstacle_target_exclusion_min_width_px', 420.0)
        self.declare_parameter('obstacle_target_exclusion_span_scale', 5.0)
        self.declare_parameter('obstacle_target_exclusion_y_margin_px', 100.0)
        self.declare_parameter('obstacle_target_exclusion_bottom_ratio', 0.98)
        self.declare_parameter('obstacle_target_exclusion_ignore_warn', True)

        # Step12: 近距离 AprilTag 对接视觉门控。
        # 这组参数只负责识别“目标近距离可见”，不直接控制底盘。
        self.declare_parameter('docking_visual_enable', True)
        self.declare_parameter('docking_visual_close_z_m', 0.75)
        self.declare_parameter('docking_visual_confirm_z_m', 0.45)
        self.declare_parameter('docking_visual_close_span_px', 190.0)
        self.declare_parameter('docking_visual_confirm_span_px', 260.0)
        self.declare_parameter('docking_visual_center_deadband_px', 180.0)

        # 读取参数。
        self.target_id = int(self.get_parameter('target_id').value)
        self.allowed_target_ids = _parse_allowed_target_ids(
            self.get_parameter('allowed_target_ids').value
        )
        self.target_select_topic = str(self.get_parameter('target_select_topic').value)
        self.task_target_topic = str(self.get_parameter('task_target_topic').value)

        self.detections_topic = str(self.get_parameter('detections_topic').value)
        self.depth_topic = str(self.get_parameter('depth_topic').value)
        self.camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)

        self.window_radius = int(self.get_parameter('window_radius').value)
        self.min_valid_pixels = int(self.get_parameter('min_valid_pixels').value)
        self.min_valid_ratio = float(self.get_parameter('min_valid_ratio').value)
        self.depth_min_m = float(self.get_parameter('depth_min_m').value)
        self.depth_max_m = float(self.get_parameter('depth_max_m').value)
        self.nav_cmd_topic = str(self.get_parameter('nav_cmd_topic').value)
        self.body_x_intercept_m = float(self.get_parameter('body_x_intercept_m').value)
        self.body_x_slope = float(self.get_parameter('body_x_slope').value)
        self.span_distance_scale_m_px = float(self.get_parameter('span_distance_scale_m_px').value)
        self.span_distance_offset_m = float(self.get_parameter('span_distance_offset_m').value)
        self.control_min_valid_ratio = float(self.get_parameter('control_min_valid_ratio').value)
        self.control_max_rgb_depth_dt_s = float(self.get_parameter('control_max_rgb_depth_dt_s').value)
        self.depth_buffer_size = int(self.get_parameter('depth_buffer_size').value)
        self.depth_match_max_dt_s = float(self.get_parameter('depth_match_max_dt_s').value)
        self.control_depth_abs_tolerance_m = float(self.get_parameter('control_depth_abs_tolerance_m').value)
        self.control_depth_rel_tolerance = float(self.get_parameter('control_depth_rel_tolerance').value)
        self.control_settle_after_motion_s = float(self.get_parameter('control_settle_after_motion_s').value)
        self.control_stable_frames = int(self.get_parameter('control_stable_frames').value)
        self.control_history_size = int(self.get_parameter('control_history_size').value)
        self.control_history_max_age_s = float(self.get_parameter('control_history_max_age_s').value)
        self.control_max_z_range_m = float(self.get_parameter('control_max_z_range_m').value)
        self.control_max_x_range_m = float(self.get_parameter('control_max_x_range_m').value)
        self.control_max_u_range_px = float(self.get_parameter('control_max_u_range_px').value)
        self.imu_gate_enable = bool(self.get_parameter('imu_gate_enable').value)
        self.camera_stationary_topic = str(self.get_parameter('camera_stationary_topic').value)
        self.imu_stationary_timeout_s = float(self.get_parameter('imu_stationary_timeout_s').value)

        self.z_max_work_m = float(self.get_parameter('z_max_work_m').value)
        self.z_approach_m = float(self.get_parameter('z_approach_m').value)
        self.z_buffer_m = float(self.get_parameter('z_buffer_m').value)
        self.z_final_m = float(self.get_parameter('z_final_m').value)
        self.z_too_close_m = float(self.get_parameter('z_too_close_m').value)
        self.x_deadband_m = float(self.get_parameter('x_deadband_m').value)
        self.arrived_x_limit_m = float(self.get_parameter('arrived_x_limit_m').value)
        self.final_align_x_limit_m = float(self.get_parameter('final_align_x_limit_m').value)
        self.buffer_x_limit_m = float(self.get_parameter('buffer_x_limit_m').value)
        self.approach_x_limit_m = float(self.get_parameter('approach_x_limit_m').value)
        self.search_x_limit_m = float(self.get_parameter('search_x_limit_m').value)
        self.final_align_back_target_z_m = float(self.get_parameter('final_align_back_target_z_m').value)

        self.print_interval = float(self.get_parameter('print_interval').value)

        # 轻量障碍物检测参数读取。
        self.obstacle_enable = bool(self.get_parameter('obstacle_enable').value)
        self.obstacle_state_topic = str(self.get_parameter('obstacle_state_topic').value)
        self.obstacle_brief_topic = str(self.get_parameter('obstacle_brief_topic').value)
        self.obstacle_rate_hz = float(self.get_parameter('obstacle_rate_hz').value)
        self.obstacle_stride = max(1, int(self.get_parameter('obstacle_stride').value))
        self.obstacle_min_depth_m = float(self.get_parameter('obstacle_min_depth_m').value)
        self.obstacle_max_depth_m = float(self.get_parameter('obstacle_max_depth_m').value)
        self.obstacle_stop_m = float(self.get_parameter('obstacle_stop_m').value)
        self.obstacle_warn_m = float(self.get_parameter('obstacle_warn_m').value)
        self.obstacle_lower_warn_m = float(self.get_parameter('obstacle_lower_warn_m').value)
        self.obstacle_lower_stop_m = float(self.get_parameter('obstacle_lower_stop_m').value)
        self.obstacle_ground_suppression_enable = bool(self.get_parameter('obstacle_ground_suppression_enable').value)
        self.obstacle_side_clear_m = float(self.get_parameter('obstacle_side_clear_m').value)
        self.obstacle_min_valid_ratio = float(self.get_parameter('obstacle_min_valid_ratio').value)
        self.obstacle_near_percentile = float(self.get_parameter('obstacle_near_percentile').value)
        self.obstacle_normal_y1_ratio = float(self.get_parameter('obstacle_normal_y1_ratio').value)
        self.obstacle_normal_y2_ratio = float(self.get_parameter('obstacle_normal_y2_ratio').value)
        self.obstacle_lower_y1_ratio = float(self.get_parameter('obstacle_lower_y1_ratio').value)
        self.obstacle_lower_y2_ratio = float(self.get_parameter('obstacle_lower_y2_ratio').value)
        self.obstacle_left_x1_ratio = float(self.get_parameter('obstacle_left_x1_ratio').value)
        self.obstacle_left_x2_ratio = float(self.get_parameter('obstacle_left_x2_ratio').value)
        self.obstacle_center_x1_ratio = float(self.get_parameter('obstacle_center_x1_ratio').value)
        self.obstacle_center_x2_ratio = float(self.get_parameter('obstacle_center_x2_ratio').value)
        self.obstacle_right_x1_ratio = float(self.get_parameter('obstacle_right_x1_ratio').value)
        self.obstacle_right_x2_ratio = float(self.get_parameter('obstacle_right_x2_ratio').value)

        # 目标区域排除参数读取。
        self.obstacle_target_exclusion_enable = bool(self.get_parameter('obstacle_target_exclusion_enable').value)
        self.obstacle_target_exclusion_z_m = float(self.get_parameter('obstacle_target_exclusion_z_m').value)
        self.obstacle_target_exclusion_timeout_s = float(self.get_parameter('obstacle_target_exclusion_timeout_s').value)
        self.obstacle_target_exclusion_min_width_px = float(self.get_parameter('obstacle_target_exclusion_min_width_px').value)
        self.obstacle_target_exclusion_span_scale = float(self.get_parameter('obstacle_target_exclusion_span_scale').value)
        self.obstacle_target_exclusion_y_margin_px = float(self.get_parameter('obstacle_target_exclusion_y_margin_px').value)
        self.obstacle_target_exclusion_bottom_ratio = float(self.get_parameter('obstacle_target_exclusion_bottom_ratio').value)
        self.obstacle_target_exclusion_ignore_warn = bool(self.get_parameter('obstacle_target_exclusion_ignore_warn').value)

        # Step12: 近距离 AprilTag 对接视觉门控参数读取。
        self.docking_visual_enable = bool(self.get_parameter('docking_visual_enable').value)
        self.docking_visual_close_z_m = float(self.get_parameter('docking_visual_close_z_m').value)
        self.docking_visual_confirm_z_m = float(self.get_parameter('docking_visual_confirm_z_m').value)
        self.docking_visual_close_span_px = float(self.get_parameter('docking_visual_close_span_px').value)
        self.docking_visual_confirm_span_px = float(self.get_parameter('docking_visual_confirm_span_px').value)
        self.docking_visual_center_deadband_px = float(self.get_parameter('docking_visual_center_deadband_px').value)

        self.last_obstacle_publish_time = 0.0
        self.latest_target_for_obstacle = None
        self.current_obstacle_exclusion_box = None

        # CvBridge 用于 ROS Image 消息和 OpenCV / numpy 数组之间的转换。
        self.bridge = CvBridge()

        # 缓存最近一帧 depth 和 camera_info。
        self.latest_depth_m = None
        self.latest_depth_encoding = None
        self.latest_depth_frame_id = None
        self.latest_depth_stamp = None
        self.depth_buffer = deque(maxlen=max(3, int(self.depth_buffer_size)))
        self.latest_camera_info = None
        self.last_print_time = 0.0
        self.motion_quiet_until = 0.0
        self.last_motion_cmd = 'STOP'
        self.motion_active = False
        self.last_motion_stop_time = 0.0
        self.latest_imu_stationary_msg_time = 0.0
        self.latest_imu_report = {
            'stationary': False,
            'reason': 'no_camera_stationary_message',
        }
        self.control_history = deque(maxlen=max(6, self.control_history_size))

        # 相机图像话题常使用 sensor_data QoS。
        # Sensor image topics should not accumulate stale frames.
        # We keep only the newest DDS sample; the node has its own depth_buffer
        # for timestamp matching after the callback receives fresh frames.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        normal_qos = QoSProfile(depth=10)

        self.target_select_sub = self.create_subscription(
            Int32,
            self.target_select_topic,
            self.target_select_callback,
            normal_qos,
        )

        self.task_target_sub = self.create_subscription(
            Int32,
            self.task_target_topic,
            self.task_target_callback,
            normal_qos,
        )

        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            sensor_qos,
        )

        self.info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            sensor_qos,
        )

        self.det_sub = self.create_subscription(
            AprilTagDetectionArray,
            self.detections_topic,
            self.det_callback,
            QoSProfile(depth=1),
        )

        self.nav_cmd_sub = self.create_subscription(
            String,
            self.nav_cmd_topic,
            self.nav_cmd_callback,
            normal_qos,
        )

        self.camera_stationary_sub = self.create_subscription(
            String,
            self.camera_stationary_topic,
            self.camera_stationary_callback,
            normal_qos,
        )

        self.pub = self.create_publisher(String, self.output_topic, 10)
        self.obstacle_pub = self.create_publisher(String, self.obstacle_state_topic, 10)
        self.obstacle_brief_pub = self.create_publisher(String, self.obstacle_brief_topic, 10)

        self.get_logger().info(
            'Target3DMonitor started for Gemini 336 aligned depth. '
            f'target_id={self.target_id}, '
            f'allowed_target_ids={sorted(self.allowed_target_ids) if self.allowed_target_ids is not None else "ALL"}, '
            f'target_select_topic={self.target_select_topic}, '
            f'detections_topic={self.detections_topic}, '
            f'depth_topic={self.depth_topic}, '
            f'camera_info_topic={self.camera_info_topic}, '
            f'output_topic={self.output_topic}, '
            f'camera_stationary_topic={self.camera_stationary_topic}, '
            f'imu_gate_enable={self.imu_gate_enable}, '
            f'window_radius={self.window_radius}, '
            f'min_valid_pixels={self.min_valid_pixels}, '
            f'min_valid_ratio={self.min_valid_ratio:.2f}, '
            f'z_thresholds=[max={self.z_max_work_m:.2f}, '
            f'approach={self.z_approach_m:.2f}, buffer={self.z_buffer_m:.2f}, '
            f'final={self.z_final_m:.2f}, too_close={self.z_too_close_m:.2f}], '
            f'x_deadband={self.x_deadband_m:.3f}, '
            f'lateral_limits=[arrived={self.arrived_x_limit_m:.2f}, '
            f'final_align={self.final_align_x_limit_m:.2f}, '
            f'buffer={self.buffer_x_limit_m:.2f}, '
            f'approach={self.approach_x_limit_m:.2f}, '
            f'search={self.search_x_limit_m:.2f}], '
            f'back_target_z={self.final_align_back_target_z_m:.2f}, '
            f'depth_buffer_size={self.depth_buffer_size}, '
            f'depth_match_max_dt_s={self.depth_match_max_dt_s:.3f}'
        )

        if self.obstacle_enable:
            self.get_logger().info(
                'Obstacle light publisher enabled inside Target3DMonitor: '
                f'state_topic={self.obstacle_state_topic}, '
                f'brief_topic={self.obstacle_brief_topic}, '
                f'rate={self.obstacle_rate_hz:.2f}Hz, '
                f'stride={self.obstacle_stride}, '
                f'thresholds=[normal STOP<{self.obstacle_stop_m:.2f}m, '
                f'normal WARN<{self.obstacle_warn_m:.2f}m, '
                f'lower STOP<{self.obstacle_lower_stop_m:.2f}m, '
                f'lower WARN<{self.obstacle_lower_warn_m:.2f}m, '
                f'side_clear>{self.obstacle_side_clear_m:.2f}m]'
            )
        else:
            self.get_logger().info('Obstacle light publisher disabled.')

    def is_allowed_target_id(self, new_target_id: int) -> bool:
        """
        【函数作用：检查状态机请求的目标 ID 是否允许被跟踪】

        默认只允许 0 和 2，防止误切到无关标签。
        """
        if self.allowed_target_ids is None:
            return True

        return int(new_target_id) in self.allowed_target_ids

    def set_active_target_id(self, new_target_id: int, source: str):
        """
        【函数作用：动态切换当前 /target_3d 跟踪的 AprilTag ID】

        状态机从 ID2 目标点切换到 ID0 home 点时，会通过 /target_3d_target_id 通知本节点。
        本节点随后只从 /detections 中选择对应 ID，并继续发布同一个 /target_3d 话题。
        """
        try:
            new_target_id = int(new_target_id)
        except Exception:
            self.get_logger().warn(f'Invalid target_id from {source}: {new_target_id}')
            return

        if not self.is_allowed_target_id(new_target_id):
            self.get_logger().warn(
                f'Ignored target_id={new_target_id} from {source}. '
                f'allowed={sorted(self.allowed_target_ids)}'
            )
            return

        if new_target_id != self.target_id:
            old = self.target_id
            self.target_id = new_target_id
            self.get_logger().info(
                f'Active target_id switched: {old} -> {self.target_id} by {source}'
            )

    def target_select_callback(self, msg: Int32):
        """
        【函数作用：接收状态机显式发来的 /target_3d_target_id】

        这是 ID2 → ID0 动态切换的主通道。
        """
        self.set_active_target_id(int(msg.data), self.target_select_topic)

    def task_target_callback(self, msg: Int32):
        """
        【函数作用：兼容普通任务下发 /task_target】

        当用户/上位机下发目标 ID 时，target_3d_monitor 也同步切换跟踪 ID。
        状态机内部切换到 home ID=0 时，仍建议使用 /target_3d_target_id。
        """
        self.set_active_target_id(int(msg.data), self.task_target_topic)

    def depth_msg_to_m(self, msg: Image):
        """
        Convert one selected depth Image to meters.

        Important:
        Do not convert every incoming depth frame in depth_callback.
        The robot only needs the depth frame matched to the AprilTag RGB stamp.
        """
        if msg is None:
            return None

        try:
            depth_raw = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )
        except Exception as exc:
            self.get_logger().warn(f'Failed to convert selected depth image: {exc}')
            return None

        if msg.encoding == '16UC1':
            return depth_raw.astype(np.float32) / 1000.0
        elif msg.encoding == '32FC1':
            return depth_raw.astype(np.float32)

        self.get_logger().warn(
            f'Unsupported depth encoding: {msg.encoding}. Expected 16UC1 or 32FC1.'
        )
        return None

    def depth_callback(self, msg: Image):
        """
        Cache raw depth Image only.

        Old behavior converted every 1280x720 depth frame to float32 and stored
        full arrays in depth_buffer. That creates CPU/memory pressure and can
        make the depth buffer lag behind RGB detections.
        """
        self.latest_depth_m = None
        self.latest_depth_encoding = msg.encoding
        self.latest_depth_frame_id = msg.header.frame_id
        self.latest_depth_stamp = msg.header.stamp

        depth_stamp_s = self.stamp_to_seconds(msg.header.stamp)
        self.depth_buffer.append({
            'stamp_s': float(depth_stamp_s),
            'stamp': msg.header.stamp,
            'msg': msg,
            'encoding': msg.encoding,
            'frame_id': msg.header.frame_id,
            'width': int(msg.width),
            'height': int(msg.height),
        })

    def camera_info_callback(self, msg: CameraInfo):
        """
        【函数作用：缓存相机内参】

        主要使用：
            fx = k[0]
            fy = k[4]
            cx = k[2]
            cy = k[5]
        """
        self.latest_camera_info = msg

    @staticmethod
    def stamp_to_seconds(stamp):
        if stamp is None:
            return float('nan')
        try:
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9
        except Exception:
            return float('nan')

    def select_depth_frame_for_detection(self, detection_stamp_s: float):
        """Return the depth frame closest to the AprilTag RGB timestamp.

        The detector publishes /detections after image processing delay.  Using
        the newest depth frame makes rgb_depth_dt_s look large and can sample the
        wrong physical instant during motion.  This buffer-based selection makes
        the timestamp gate meaningful instead of merely relaxing it.
        """
        if not self.depth_buffer:
            return None

        if not np.isfinite(detection_stamp_s):
            return self.depth_buffer[-1]

        return min(
            self.depth_buffer,
            key=lambda item: abs(float(item.get('stamp_s', float('inf'))) - float(detection_stamp_s)),
        )

    def nav_cmd_callback(self, msg: String):
        """Invalidate control samples whenever the chassis receives motion.

        V2 rule: the fixed settle timer starts from STOP, not from the first
        motion command.  IMU logs showed that the physical peak vibration may
        appear 0.7-0.9 s after STOP, so using the motion command timestamp is
        not conservative enough.
        """
        cmd = str(msg.data).strip().upper()
        now = time.time()
        if not cmd:
            return

        self.last_motion_cmd = cmd
        if cmd != 'STOP':
            self.motion_active = True
            # Fallback protection in case a STOP message is not observed.
            self.motion_quiet_until = max(
                self.motion_quiet_until,
                now + self.control_settle_after_motion_s,
            )
            self.control_history.clear()
            return

        if self.motion_active:
            self.motion_active = False
            self.last_motion_stop_time = now
            self.motion_quiet_until = now + self.control_settle_after_motion_s
            self.control_history.clear()

    def camera_stationary_callback(self, msg: String):
        try:
            data = json.loads(str(msg.data))
            if not isinstance(data, dict):
                raise ValueError('camera_stationary payload is not a dict')
        except Exception as exc:
            data = {
                'stationary': False,
                'reason': f'camera_stationary_json_error:{exc}',
            }
        self.latest_imu_report = data
        self.latest_imu_stationary_msg_time = time.time()

    def imu_gate_ok(self):
        if not self.imu_gate_enable:
            return True, 'imu_gate_disabled'

        now = time.time()
        age_s = now - self.latest_imu_stationary_msg_time if self.latest_imu_stationary_msg_time > 0 else float('inf')
        if age_s > self.imu_stationary_timeout_s:
            return False, f'imu_stationary_stale_{age_s:.2f}s'

        stationary = bool(self.latest_imu_report.get('stationary', False))
        if not stationary:
            reason = str(self.latest_imu_report.get('reason', 'imu_not_stationary'))
            return False, reason

        return True, 'imu_stationary'

    def estimate_z_by_span(self, span_x):
        if not np.isfinite(span_x) or float(span_x) <= 1e-6:
            return float('nan')
        return (
            self.span_distance_scale_m_px / float(span_x)
            + self.span_distance_offset_m
        )

    def body_reference_x(self, z_m):
        if not np.isfinite(z_m):
            return float('nan')
        return self.body_x_intercept_m + self.body_x_slope * float(z_m)

    def body_reference_u(self, z_m, fx, cx):
        x_ref = self.body_reference_x(z_m)
        if not np.isfinite(x_ref) or not np.isfinite(fx) or abs(float(fx)) < 1e-6:
            return float('nan')
        return float(cx) + float(fx) * x_ref / float(z_m)

    def update_control_history(self, sample, raw_quality_ok):
        """Return stable medians only after motion settle and consistent frames."""
        now = time.time()
        if now < self.motion_quiet_until:
            self.control_history.clear()
            remain = self.motion_quiet_until - now
            return False, None, f'motion_settle_{remain:.2f}s'

        imu_ok, imu_reason = self.imu_gate_ok()
        if not imu_ok:
            self.control_history.clear()
            return False, None, f'imu_gate_{imu_reason}'

        while self.control_history and (
            now - float(self.control_history[0]['wall_time']) > self.control_history_max_age_s
        ):
            self.control_history.popleft()

        if not raw_quality_ok:
            self.control_history.clear()
            return False, None, str(sample.get('raw_quality_reason', 'raw_quality_reject'))

        if self.control_history:
            last = self.control_history[-1]
            if (
                int(last['id']) != int(sample['id'])
                or now - float(last['wall_time']) > 1.0
            ):
                self.control_history.clear()

        stored = dict(sample)
        stored['wall_time'] = now
        self.control_history.append(stored)

        if len(self.control_history) < self.control_stable_frames:
            return False, None, f'collecting_{len(self.control_history)}_of_{self.control_stable_frames}'

        recent = list(self.control_history)[-self.control_stable_frames:]
        z_values = [float(item['z']) for item in recent]
        x_values = [float(item['x_body']) for item in recent]
        u_values = [float(item['u']) for item in recent]

        z_range = max(z_values) - min(z_values)
        x_range = max(x_values) - min(x_values)
        u_range = max(u_values) - min(u_values)
        if z_range > self.control_max_z_range_m:
            return False, None, f'z_unstable_range_{z_range:.3f}'
        if x_range > self.control_max_x_range_m:
            return False, None, f'x_unstable_range_{x_range:.3f}'
        if u_range > self.control_max_u_range_px:
            return False, None, f'u_unstable_range_{u_range:.1f}'

        stable = {
            'x_body': float(np.median(x_values)),
            'z': float(np.median(z_values)),
            'u': float(np.median(u_values)),
            'z_range_m': float(z_range),
            'x_range_m': float(x_range),
            'u_range_px': float(u_range),
            'frames': int(len(recent)),
        }
        return True, stable, 'stable'

    def update_latest_target_for_obstacle(self, chosen_id, u, v, span_x, span_y, z_m, valid):
        """
        【函数作用：缓存最近一次可用的目标 AprilTag 几何信息】

        障碍物检测在 depth_callback 中低频运行，而 AprilTag 三维定位在 det_callback 中运行。
        为了在避障 ROI 中排除“当前正在接近的目标本体”，这里缓存最新目标的：
            id / u / v / span_x / span_y / z / valid / stamp。
        """
        try:
            z_val = float(z_m)
        except Exception:
            z_val = float('nan')

        self.latest_target_for_obstacle = {
            'id': int(chosen_id) if chosen_id is not None else int(self.target_id),
            'target_id': int(self.target_id),
            'u': float(u),
            'v': float(v),
            'span_x': float(span_x) if np.isfinite(span_x) else float('nan'),
            'span_y': float(span_y) if np.isfinite(span_y) else float('nan'),
            'z': z_val,
            'valid': bool(valid and np.isfinite(z_val)),
            'stamp': time.time(),
        }

    def get_obstacle_target_exclusion_box(self, depth_m):
        """
        【函数作用：计算目标区域排除框】

        当当前 active AprilTag 已经进入近距离 docking 区域时，
        AprilTag 板子、支架、底座本来就是任务目标的一部分，不能被当成普通障碍物。

        本函数返回一个像素矩形：
            (x1, y1, x2, y2)
        后续障碍物 ROI 统计会把该矩形内的 depth 置为 NaN，从而不参与 near_m 计算。
        """
        if not self.obstacle_target_exclusion_enable:
            return None

        target = self.latest_target_for_obstacle
        if not target:
            return None

        now = time.time()
        if now - float(target.get('stamp', 0.0)) > self.obstacle_target_exclusion_timeout_s:
            return None

        if int(target.get('id', -999)) != int(self.target_id):
            return None

        if not bool(target.get('valid', False)):
            return None

        z = float(target.get('z', float('nan')))
        if (not np.isfinite(z)) or z > self.obstacle_target_exclusion_z_m:
            return None

        h, w = depth_m.shape[:2]
        u = float(target.get('u', w * 0.5))
        v = float(target.get('v', h * 0.5))
        span_x = float(target.get('span_x', float('nan')))

        if not np.isfinite(span_x) or span_x <= 1.0:
            span_x = 0.0

        # 宽度要覆盖 AprilTag 板子、竖杆和底座。近距离时 span_x 较大；
        # 但 tag 本体窄，所以设置 min_width_px，防止只排除 tag 黑白块而漏掉支架/底座。
        box_w = max(
            self.obstacle_target_exclusion_min_width_px,
            span_x * self.obstacle_target_exclusion_span_scale,
        )

        x1 = int(max(0, round(u - box_w * 0.5)))
        x2 = int(min(w, round(u + box_w * 0.5)))

        # y 从 tag 上方一点开始，一直排除到图像底部附近。
        # 这样可以同时排除 tag 板、支架和底座。
        y1 = int(max(0, round(v - self.obstacle_target_exclusion_y_margin_px)))
        y2 = int(min(h, round(h * self.obstacle_target_exclusion_bottom_ratio)))

        if x2 <= x1 or y2 <= y1:
            return None

        return {
            'active': True,
            'box_px': [int(x1), int(y1), int(x2), int(y2)],
            'target_id': int(self.target_id),
            'u': round(float(u), 1),
            'v': round(float(v), 1),
            'z_m': round(float(z), 3),
            'span_x': round(float(span_x), 1),
            'reason': 'active_target_close_docking_region',
        }

    def _round_maybe(self, value, ndigits=3):
        """
        【函数作用：把障碍物距离字段转成便于 JSON 显示的值】
        """
        if value is None:
            return None
        try:
            if not np.isfinite(value):
                return None
            return round(float(value), ndigits)
        except Exception:
            return None

    def obstacle_roi_slice(self, depth_m, x1_ratio, x2_ratio, y1_ratio, y2_ratio):
        """
        【函数作用：从已有 depth_m 中取障碍物检测 ROI】

        注意：这里不再额外订阅 depth，也不再额外转换整张图，
        只复用 target_3d_monitor.py 已经得到的 latest_depth_m。
        """
        h, w = depth_m.shape[:2]
        x1 = max(0, min(w - 1, int(w * x1_ratio)))
        x2 = max(x1 + 1, min(w, int(w * x2_ratio)))
        y1 = max(0, min(h - 1, int(h * y1_ratio)))
        y2 = max(y1 + 1, min(h, int(h * y2_ratio)))

        stride = self.obstacle_stride
        roi = depth_m[y1:y2:stride, x1:x2:stride]

        # 目标区域排除：把当前靠近的 AprilTag 目标板/支架/底座从障碍物 ROI 中剔除。
        exclusion = getattr(self, 'current_obstacle_exclusion_box', None)
        if exclusion and exclusion.get('active'):
            ex_x1, ex_y1, ex_x2, ex_y2 = exclusion.get('box_px', [0, 0, 0, 0])
            if not (ex_x2 <= x1 or ex_x1 >= x2 or ex_y2 <= y1 or ex_y1 >= y2):
                roi = roi.copy()
                xs = np.arange(x1, x2, stride)
                ys = np.arange(y1, y2, stride)
                xmask = (xs >= ex_x1) & (xs < ex_x2)
                ymask = (ys >= ex_y1) & (ys < ex_y2)
                if np.any(xmask) and np.any(ymask):
                    roi[np.ix_(ymask, xmask)] = np.nan

        return roi

    def obstacle_roi_stats(self, roi):
        """
        【函数作用：计算单个 ROI 的轻量障碍物统计量】

        使用低分位数作为 near_m，不使用单点最小值，降低噪声误判。
        """
        total = int(roi.size)
        if total <= 0:
            return {'valid': False, 'near_m': None, 'valid_ratio': 0.0}

        valid_mask = np.isfinite(roi)
        valid_mask &= roi >= self.obstacle_min_depth_m
        valid_mask &= roi <= self.obstacle_max_depth_m
        vals = roi[valid_mask]
        valid_count = int(vals.size)
        valid_ratio = float(valid_count / total) if total > 0 else 0.0

        if valid_count <= 0 or valid_ratio < self.obstacle_min_valid_ratio:
            return {
                'valid': False,
                'near_m': None,
                'valid_ratio': round(valid_ratio, 3),
            }

        near_m = float(np.percentile(vals, self.obstacle_near_percentile))
        return {
            'valid': True,
            'near_m': round(near_m, 3),
            'valid_ratio': round(valid_ratio, 3),
        }

    def obstacle_choose_nearer(self, a, b):
        """
        【函数作用：normal ROI 与 lower ROI 取更近的有效距离】
        """
        if a.get('valid') and b.get('valid'):
            return a if a.get('near_m') <= b.get('near_m') else b
        if a.get('valid'):
            return a
        if b.get('valid'):
            return b
        return {
            'valid': False,
            'near_m': None,
            'valid_ratio': max(float(a.get('valid_ratio', 0.0)), float(b.get('valid_ratio', 0.0))),
        }

    def analyze_obstacle_depth_light(self, depth_m):
        """
        【函数作用：轻量障碍物检测】

        设计目标：
            1. 同时识别正常高度障碍物和低高度障碍物；
            2. 只复用已有 depth_m，不新增独立 depth 订阅者；
            3. 低频 + stride 降采样，尽量不影响 AprilTag 闭环；
            4. 第一阶段只发布结果，不控制小车。
        """
        # 计算目标区域排除框。若当前 AprilTag 目标已经进入 docking 近距离区域，
        # 则不把目标板、支架、底座当作普通障碍物。
        self.current_obstacle_exclusion_box = self.get_obstacle_target_exclusion_box(depth_m)

        # normal band：正常高度障碍物。
        left_normal = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_left_x1_ratio, self.obstacle_left_x2_ratio,
            self.obstacle_normal_y1_ratio, self.obstacle_normal_y2_ratio
        ))
        center_normal = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_center_x1_ratio, self.obstacle_center_x2_ratio,
            self.obstacle_normal_y1_ratio, self.obstacle_normal_y2_ratio
        ))
        right_normal = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_right_x1_ratio, self.obstacle_right_x2_ratio,
            self.obstacle_normal_y1_ratio, self.obstacle_normal_y2_ratio
        ))

        # lower band：低高度障碍物。
        left_lower = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_left_x1_ratio, self.obstacle_left_x2_ratio,
            self.obstacle_lower_y1_ratio, self.obstacle_lower_y2_ratio
        ))
        center_lower = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_center_x1_ratio, self.obstacle_center_x2_ratio,
            self.obstacle_lower_y1_ratio, self.obstacle_lower_y2_ratio
        ))
        right_lower = self.obstacle_roi_stats(self.obstacle_roi_slice(
            depth_m, self.obstacle_right_x1_ratio, self.obstacle_right_x2_ratio,
            self.obstacle_lower_y1_ratio, self.obstacle_lower_y2_ratio
        ))

        def severity_from_near(near_m, warn_m, stop_m):
            if near_m is None:
                return 0
            try:
                v = float(near_m)
            except Exception:
                return 0
            if not np.isfinite(v):
                return 0
            if v < stop_m:
                return 2
            if v < warn_m:
                return 1
            return 0

        # =========================
        # 地面/反光抑制版决策逻辑
        # =========================
        # normal ROI 用于正常高度障碍物，WARN 阈值仍保持 obstacle_warn_m。
        # lower ROI 用于低矮障碍物，但 lower ROI 容易看到地面/蓝色地面反光；
        # 因此 lower ROI 单独使用更保守的 lower_warn_m。
        #
        # 典型误判：
        #   Cn≈1.2m, Clow≈0.78m, obstacle_warn_m=0.80
        #   旧逻辑取 min(Cn, Clow)=0.78 -> WARN
        #   实际是地面，不应阻断 AprilTag 闭环。
        #
        # 新逻辑：
        #   normal: Cn < 0.80 才 WARN
        #   lower : Clow < 0.70 才 WARN，Clow < 0.55 才 STOP
        #   否则 lower 只作为观测值，不参与阻断。
        c_normal = center_normal.get('near_m') if center_normal.get('valid') else None
        c_lower = center_lower.get('near_m') if center_lower.get('valid') else None

        normal_severity = severity_from_near(c_normal, self.obstacle_warn_m, self.obstacle_stop_m)
        lower_severity = severity_from_near(c_lower, self.obstacle_lower_warn_m, self.obstacle_lower_stop_m)

        if self.obstacle_ground_suppression_enable:
            decision_severity = max(normal_severity, lower_severity)
        else:
            # 兼容旧逻辑：不启用地面抑制时，仍使用 normal/lower 更近值。
            old_center = self.obstacle_choose_nearer(center_normal, center_lower)
            old_c = old_center.get('near_m') if old_center.get('valid') else None
            decision_severity = severity_from_near(old_c, self.obstacle_warn_m, self.obstacle_stop_m)

        if decision_severity == 2:
            level = 'STOP'
            has_obstacle = True
            action_hint = 'STOP'
        elif decision_severity == 1:
            level = 'WARN'
            has_obstacle = True
            action_hint = 'NO_FORWARD'
        else:
            level = 'CLEAR'
            has_obstacle = False
            action_hint = 'NONE'

        # 决策用中心距离：用于 /obstacle_state 给状态机和底盘看。
        # 如果 lower 只是地面/反光，不应把 0.78m 写成 center_near_m 导致底盘误判。
        center_source = 'none'
        center = {'valid': False, 'near_m': None, 'valid_ratio': 0.0}
        if decision_severity > 0:
            if lower_severity >= normal_severity and center_lower.get('valid'):
                center = center_lower
                center_source = 'lower'
            elif center_normal.get('valid'):
                center = center_normal
                center_source = 'normal'
            elif center_lower.get('valid'):
                center = center_lower
                center_source = 'lower'
        else:
            if center_normal.get('valid'):
                center = center_normal
                center_source = 'normal_clear'
            elif center_lower.get('valid'):
                center = center_lower
                center_source = 'lower_clear_observe_only'

        # 左右 free_side 仍然参考 normal/lower 的较近值；
        # 这只用于“哪边更空”的观测，不直接触发前进阻断。
        left = self.obstacle_choose_nearer(left_normal, left_lower)
        right = self.obstacle_choose_nearer(right_normal, right_lower)

        center_near = center.get('near_m')
        left_near = left.get('near_m')
        right_near = right.get('near_m')

        left_clear = bool(left.get('valid') and left_near is not None and left_near >= self.obstacle_side_clear_m)
        right_clear = bool(right.get('valid') and right_near is not None and right_near >= self.obstacle_side_clear_m)

        if left_clear and right_clear:
            free_side = 'LEFT' if left_near >= right_near else 'RIGHT'
        elif left_clear:
            free_side = 'LEFT'
        elif right_clear:
            free_side = 'RIGHT'
        else:
            free_side = 'BLOCKED' if (left.get('valid') or right.get('valid')) else 'UNKNOWN'

        if level == 'STOP' and free_side == 'BLOCKED':
            action_hint = 'TURN_AROUND_CHECK_BACK'
        elif level == 'STOP' and free_side == 'LEFT':
            action_hint = 'TURN_LEFT_OR_STOP'
        elif level == 'STOP' and free_side == 'RIGHT':
            action_hint = 'TURN_RIGHT_OR_STOP'

        target_exclusion = self.current_obstacle_exclusion_box
        target_exclusion_active = bool(target_exclusion and target_exclusion.get('active'))

        # target docking override:
        # 当前 active AprilTag 已经进入近距离对接区时，目标板、支架、底座可能会落入 center ROI。
        # 这类“目标本体”不能被当作普通障碍物，否则会阻断 FINAL_ALIGN / ARRIVED。
        #
        # 安全条件：
        #   1. target_exclusion_active=True，说明当前 active tag 近距离可见；
        #   2. 左右两侧没有明显近距离障碍，说明近物主要在目标中心区域；
        #   3. 若是 STOP，只忽略“边缘型 STOP”：center_near 不小于 0.40m，避免极近危险物被忽略。
        if target_exclusion_active:
            try:
                target_z_for_excl = float(target_exclusion.get('z_m', float('nan')))
            except Exception:
                target_z_for_excl = float('nan')

            left_clear_for_docking = (
                (not left.get('valid')) or
                (left_near is None) or
                (left_near >= self.obstacle_side_clear_m)
            )
            right_clear_for_docking = (
                (not right.get('valid')) or
                (right_near is None) or
                (right_near >= self.obstacle_side_clear_m)
            )
            sides_clear_for_docking = bool(left_clear_for_docking and right_clear_for_docking)

            center_not_too_close = (
                center_near is not None and
                np.isfinite(center_near) and
                center_near >= 0.40
            )

            close_target_docking = (
                np.isfinite(target_z_for_excl) and
                target_z_for_excl <= 0.90
            )

            # 第八步：近距离目标对接强豁免。
            # 实测显示：target_excl=True 时，AprilTag 板、支架、底座会同时污染 center/right ROI，
            # 旧逻辑要求 left/right 全部 clear，导致 R≈0.48m 时仍然 STOP，无法进入 FINAL_ALIGN。
            #
            # 新逻辑：只要当前 active target 已进入近距离对接区，且中心距离不是极近危险值，
            # 就把当前 WARN/STOP 视为目标本体，交还给原 AprilTag 对接逻辑。
            #
            # 安全底线：center_near < 0.35m 仍不忽略，继续 STOP。
            center_not_extreme_danger = (
                center_near is not None and
                np.isfinite(center_near) and
                center_near >= 0.35
            )

            target_body_override = bool(
                close_target_docking and
                center_not_extreme_danger and
                level in ['WARN', 'STOP', 'UNKNOWN']
            )

            if target_body_override:
                old_level = level
                level = 'CLEAR'
                has_obstacle = False
                action_hint = f'TARGET_DOCKING_IGNORE_{old_level}_BODY'

            elif self.obstacle_target_exclusion_ignore_warn and level == 'WARN' and sides_clear_for_docking:
                level = 'CLEAR'
                has_obstacle = False
                action_hint = 'TARGET_DOCKING_IGNORE_WARN'

            elif level == 'STOP' and close_target_docking and sides_clear_for_docking and center_not_too_close:
                # 保留第七步原有逻辑作为次级兜底。
                level = 'CLEAR'
                has_obstacle = False
                action_hint = 'TARGET_DOCKING_IGNORE_CENTER_STOP'

            elif level == 'UNKNOWN':
                level = 'CLEAR'
                has_obstacle = False
                action_hint = 'TARGET_DOCKING_IGNORE_UNKNOWN'


        h, w = depth_m.shape[:2]
        return {
            'ok': True,
            'source': 'target_3d_monitor_obstacle_light',
            'control_effect': 'observe_only_no_control',
            'level': level,
            'has_obstacle': bool(has_obstacle),
            'center_near_m': self._round_maybe(center_near),
            'left_near_m': self._round_maybe(left_near),
            'right_near_m': self._round_maybe(right_near),
            'free_side': free_side,
            'action_hint': action_hint,
            'center_source': center_source,
            'ground_suppression_active': bool(self.obstacle_ground_suppression_enable),
            'center_normal_severity': int(normal_severity),
            'center_lower_severity': int(lower_severity),
            'target_exclusion_active': target_exclusion_active,
            'target_exclusion': target_exclusion if target_exclusion_active else None,
            'center_valid': bool(center.get('valid')),
            'left_valid': bool(left.get('valid')),
            'right_valid': bool(right.get('valid')),
            'center_valid_ratio': center.get('valid_ratio'),
            'left_valid_ratio': left.get('valid_ratio'),
            'right_valid_ratio': right.get('valid_ratio'),
            'center_normal_near_m': self._round_maybe(center_normal.get('near_m')),
            'center_lower_near_m': self._round_maybe(center_lower.get('near_m')),
            'left_normal_near_m': self._round_maybe(left_normal.get('near_m')),
            'left_lower_near_m': self._round_maybe(left_lower.get('near_m')),
            'right_normal_near_m': self._round_maybe(right_normal.get('near_m')),
            'right_lower_near_m': self._round_maybe(right_lower.get('near_m')),
            'depth_width': int(w),
            'depth_height': int(h),
            'stride': int(self.obstacle_stride),
            'rate_hz': float(self.obstacle_rate_hz),
            'thresholds_m': {
                'stop_m': float(self.obstacle_stop_m),
                'warn_m': float(self.obstacle_warn_m),
                'lower_warn_m': float(self.obstacle_lower_warn_m),
                'lower_stop_m': float(self.obstacle_lower_stop_m),
                'side_clear_m': float(self.obstacle_side_clear_m),
            },
            'roi': {
                'normal_y': [self.obstacle_normal_y1_ratio, self.obstacle_normal_y2_ratio],
                'lower_y': [self.obstacle_lower_y1_ratio, self.obstacle_lower_y2_ratio],
                'left_x': [self.obstacle_left_x1_ratio, self.obstacle_left_x2_ratio],
                'center_x': [self.obstacle_center_x1_ratio, self.obstacle_center_x2_ratio],
                'right_x': [self.obstacle_right_x1_ratio, self.obstacle_right_x2_ratio],
            },
            'stamp': time.time(),
        }

    def make_obstacle_brief(self, state):
        """
        【函数作用：生成便于终端观察的简短障碍物状态】
        """
        def fmt(value):
            if value is None:
                return 'None'
            try:
                return f'{float(value):.3f}'
            except Exception:
                return str(value)

        return (
            f"level={state.get('level')} obs={state.get('has_obstacle')} "
            f"C={fmt(state.get('center_near_m'))}m "
            f"L={fmt(state.get('left_near_m'))}m "
            f"R={fmt(state.get('right_near_m'))}m "
            f"free={state.get('free_side')} hint={state.get('action_hint')} "
            f"src={state.get('center_source')} gnd_sup={state.get('ground_suppression_active')} "
            f"target_excl={state.get('target_exclusion_active')} "
            f"Cn={fmt(state.get('center_normal_near_m'))}m "
            f"Clow={fmt(state.get('center_lower_near_m'))}m "
            f"stride={state.get('stride')} rate={state.get('rate_hz')}Hz "
            f"mode=observe_only"
        )

    def maybe_publish_obstacle_state(self):
        """
        【函数作用：按低频发布 /obstacle_state 和 /obstacle_brief】

        该函数从 depth_callback 中调用，复用最新 depth_m。
        不影响 /target_3d 的计算逻辑。
        """
        if not self.obstacle_enable:
            return
        if self.latest_depth_m is None:
            return

        now = time.time()
        min_dt = 1.0 / max(1e-6, self.obstacle_rate_hz)
        if now - self.last_obstacle_publish_time < min_dt:
            return
        self.last_obstacle_publish_time = now

        try:
            state = self.analyze_obstacle_depth_light(self.latest_depth_m)
        except Exception as exc:
            state = {
                'ok': False,
                'source': 'target_3d_monitor_obstacle_light',
                'control_effect': 'observe_only_no_control',
                'level': 'ERROR',
                'has_obstacle': False,
                'center_near_m': None,
                'left_near_m': None,
                'right_near_m': None,
                'free_side': 'UNKNOWN',
                'action_hint': 'NONE',
                'error': str(exc),
                'stamp': time.time(),
            }

        msg_state = String()
        msg_state.data = json.dumps(state, ensure_ascii=False)
        self.obstacle_pub.publish(msg_state)

        msg_brief = String()
        msg_brief.data = self.make_obstacle_brief(state)
        self.obstacle_brief_pub.publish(msg_brief)

    def get_distance_stage_by_z(self, z_m):
        """
        【函数作用：根据真实深度 Z 判断距离阶段】

        这是真正替代旧 span_x 判距的函数。

        输入：
            z_m:
                目标中心点深度，单位 m。

        返回：
            字符串距离阶段：

                DEPTH_INVALID
                OUT_OF_RANGE
                APPROACH
                BUFFER
                FINAL_ALIGN
                ARRIVED
                TOO_CLOSE

        注意：
            这些阶段只表达“距离状态”，不直接驱动电机。
            状态机可根据该字段或直接根据 z 值决定 /nav_cmd。
        """
        if z_m is None:
            return 'DEPTH_INVALID'

        if not np.isfinite(z_m):
            return 'DEPTH_INVALID'

        if z_m > self.z_max_work_m:
            return 'OUT_OF_RANGE'

        if z_m > self.z_approach_m:
            return 'APPROACH'

        if z_m > self.z_buffer_m:
            return 'BUFFER'

        if z_m > self.z_final_m:
            return 'FINAL_ALIGN'

        if z_m >= self.z_too_close_m:
            return 'ARRIVED'

        return 'TOO_CLOSE'

    def get_lateral_stage_by_x(self, x_m):
        """
        【函数作用：根据真实横向偏差 X 判断目标在左、中、右】

        输入：
            x_m:
                目标相对相机光心的横向偏差，单位 m。

        返回：
            UNKNOWN
            LEFT
            CENTER
            RIGHT

        坐标约定：
            X < 0：目标在图像左侧；
            X > 0：目标在图像右侧。
        """
        if x_m is None or not np.isfinite(x_m):
            return 'UNKNOWN'

        if x_m < -self.x_deadband_m:
            return 'LEFT'

        if x_m > self.x_deadband_m:
            return 'RIGHT'

        return 'CENTER'

    def get_lateral_control_zone_by_xz(self, x_m, distance_stage_by_z):
        """
        【函数作用：结合 Z 阶段和横向偏差 X，给状态机提供更细的横向控制区间】

        注意：
            这个函数只输出“建议标签”，不直接控制底盘。
            状态机可以根据该字段决定是否 MICRO_FORWARD、MICRO_LEFT、MICRO_RIGHT 或 MICRO_BACKWARD。

        输出标签含义：
            UNKNOWN：无有效 X 或阶段未知；

            ARRIVED_LATERAL_OK：
                Z 已在 ARRIVED 区，且 |X|≤arrived_x_limit_m，可作为到达候选；

            ARRIVED_Z_BUT_LATERAL_NOT_ALIGNED：
                Z 已到，但 |X|>arrived_x_limit_m；不应抓取，建议先倒回 FINAL_ALIGN；

            FINAL_ALIGN_READY_TO_FORWARD：
                FINAL_ALIGN 区且 |X|≤arrived_x_limit_m，可小步前进；

            FINAL_ALIGN_CORRECT_LATERAL：
                FINAL_ALIGN 区且 |X|≤final_align_x_limit_m，应先左右微调；

            FINAL_ALIGN_LATERAL_TOO_LARGE：
                FINAL_ALIGN 区但横向偏差过大，不建议继续前进；

            BUFFER_CENTER / BUFFER_CORRECT_LATERAL / BUFFER_LATERAL_TOO_LARGE：
                BUFFER 阶段对应横向状态；

            APPROACH_WORK_ZONE / APPROACH_SEARCH_ZONE / APPROACH_LATERAL_OUTSIDE：
                APPROACH 阶段对应横向状态。
        """
        if x_m is None or not np.isfinite(x_m):
            return 'UNKNOWN'

        if distance_stage_by_z in ('DEPTH_INVALID', 'OUT_OF_RANGE'):
            return 'UNKNOWN'

        ax = abs(float(x_m))

        if distance_stage_by_z == 'TOO_CLOSE':
            return 'TOO_CLOSE_BACKWARD_REQUIRED'

        if distance_stage_by_z == 'ARRIVED':
            if ax <= self.arrived_x_limit_m:
                return 'ARRIVED_LATERAL_OK'
            return 'ARRIVED_Z_BUT_LATERAL_NOT_ALIGNED'

        if distance_stage_by_z == 'FINAL_ALIGN':
            if ax <= self.arrived_x_limit_m:
                return 'FINAL_ALIGN_READY_TO_FORWARD'
            if ax <= self.final_align_x_limit_m:
                return 'FINAL_ALIGN_CORRECT_LATERAL'
            return 'FINAL_ALIGN_LATERAL_TOO_LARGE'

        if distance_stage_by_z == 'BUFFER':
            if ax <= self.arrived_x_limit_m:
                return 'BUFFER_CENTER'
            if ax <= self.buffer_x_limit_m:
                return 'BUFFER_CORRECT_LATERAL'
            if ax <= self.approach_x_limit_m:
                return 'BUFFER_LATERAL_LARGE_CORRECT_FIRST'
            return 'BUFFER_LATERAL_TOO_LARGE'

        if distance_stage_by_z == 'APPROACH':
            if ax <= self.approach_x_limit_m:
                return 'APPROACH_WORK_ZONE'
            if ax <= self.search_x_limit_m:
                return 'APPROACH_SEARCH_ZONE'
            return 'APPROACH_LATERAL_OUTSIDE'

        return 'UNKNOWN'

    def get_lateral_control_hint(self, x_m, distance_stage_by_z, lateral_control_zone):
        """
        【函数作用：根据横向控制区间生成给状态机看的文字提示】

        这不是底盘命令，只是调试/状态机参考字段。
        真正命令方向还需要状态机结合底盘 MICRO_LEFT / MICRO_RIGHT 的实车方向映射决定。
        """
        if x_m is None or not np.isfinite(x_m):
            return 'NO_VALID_X_STOP_OR_SEARCH'

        if lateral_control_zone == 'TOO_CLOSE_BACKWARD_REQUIRED':
            return 'TOO_CLOSE_STOP_OR_BACKWARD'

        if lateral_control_zone == 'ARRIVED_LATERAL_OK':
            return 'ARRIVED_CANDIDATE_STOP_AND_CONFIRM_FRAMES'

        if lateral_control_zone == 'ARRIVED_Z_BUT_LATERAL_NOT_ALIGNED':
            return 'BACK_TO_FINAL_ALIGN_BEFORE_LATERAL_CORRECTION'

        if lateral_control_zone == 'FINAL_ALIGN_READY_TO_FORWARD':
            return 'MICRO_FORWARD_ALLOWED'

        if lateral_control_zone in ('FINAL_ALIGN_CORRECT_LATERAL', 'BUFFER_CORRECT_LATERAL', 'BUFFER_LATERAL_LARGE_CORRECT_FIRST'):
            return 'CORRECT_LATERAL_FIRST'

        if lateral_control_zone == 'FINAL_ALIGN_LATERAL_TOO_LARGE':
            return 'STOP_FORWARD_CORRECT_LATERAL_OR_REACQUIRE'

        if lateral_control_zone == 'BUFFER_CENTER':
            return 'SLOW_FORWARD_ALLOWED'

        if lateral_control_zone == 'BUFFER_LATERAL_TOO_LARGE':
            return 'STOP_FORWARD_REALIGN'

        if lateral_control_zone == 'APPROACH_WORK_ZONE':
            return 'APPROACH_WITH_LATERAL_CORRECTION_ALLOWED'

        if lateral_control_zone == 'APPROACH_SEARCH_ZONE':
            return 'REALIGN_DO_NOT_STRAIGHT_FORWARD'

        if lateral_control_zone == 'APPROACH_LATERAL_OUTSIDE':
            return 'TARGET_TOO_LATERAL_SEARCH_REQUIRED'

        return 'UNKNOWN'

    def get_median_depth(self, u: float, v: float, depth_m=None):
        """
        【函数作用：在 AprilTag 中心点附近取 ROI 深度中位数】

        返回：
            z_m          ：ROI 中有效深度的中位数，单位 m；
            valid_pixels ：ROI 中有效深度像素数量；
            total_pixels ：ROI 总像素数量；
            valid_ratio  ：有效像素比例。
        """
        if depth_m is None:
            depth_m = self.latest_depth_m

        if depth_m is None:
            return None, 0, 0, 0.0

        h, w = depth_m.shape[:2]
        u_i = int(round(u))
        v_i = int(round(v))

        if u_i < 0 or u_i >= w or v_i < 0 or v_i >= h:
            return None, 0, 0, 0.0

        r = self.window_radius

        x0 = max(0, u_i - r)
        x1 = min(w, u_i + r + 1)
        y0 = max(0, v_i - r)
        y1 = min(h, v_i + r + 1)

        roi = depth_m[y0:y1, x0:x1].astype(np.float32).reshape(-1)
        total_pixels = int(roi.size)

        valid = roi[np.isfinite(roi)]
        valid = valid[(valid >= self.depth_min_m) & (valid <= self.depth_max_m)]

        valid_pixels = int(valid.size)
        valid_ratio = valid_pixels / total_pixels if total_pixels > 0 else 0.0

        if valid_pixels < self.min_valid_pixels:
            return None, valid_pixels, total_pixels, valid_ratio

        if valid_ratio < self.min_valid_ratio:
            return None, valid_pixels, total_pixels, valid_ratio

        return float(np.median(valid)), valid_pixels, total_pixels, valid_ratio

    def choose_detection(self, msg: AprilTagDetectionArray):
        """
        【函数作用：从多个 AprilTag 检测结果中选择目标】

        target_id >= 0：只选择指定 ID；
        target_id <  0：不限定 ID，选择 decision_margin 最大的标签。
        """
        candidates = []

        for det in msg.detections:
            tag_id = _get_detection_id(det)

            if self.target_id >= 0:
                if tag_id == self.target_id:
                    candidates.append(det)
            else:
                candidates.append(det)

        if not candidates:
            return None

        return max(candidates, key=lambda d: float(getattr(d, 'decision_margin', 0.0)))

    def det_callback(self, msg: AprilTagDetectionArray):
        """
        【函数作用：主融合回调，计算 AprilTag 的三维坐标并发布 /target_3d】

        每当 /detections 收到新检测结果时触发。
        """
        if self.latest_camera_info is None:
            return

        chosen = self.choose_detection(msg)
        if chosen is None:
            return

        center = _get_detection_center(chosen)
        if center is None:
            self.get_logger().warn(
                'Cannot read AprilTag center. Check /detections message fields.'
            )
            return

        u, v = center

        chosen_id = _get_detection_id(chosen)
        if chosen_id is None:
            chosen_id = self.target_id

        # span_x / span_y 仍然输出，但只作为观测量，不再作为距离判断依据。
        if hasattr(chosen, 'corners') and len(chosen.corners) > 0:
            xs = [float(p.x) for p in chosen.corners]
            ys = [float(p.y) for p in chosen.corners]
            span_x = max(xs) - min(xs)
            span_y = max(ys) - min(ys)
        else:
            span_x = float('nan')
            span_y = float('nan')

        area_px = span_x * span_y if np.isfinite(span_x) and np.isfinite(span_y) else float('nan')
        span_ratio = span_y / span_x if np.isfinite(span_x) and span_x > 1e-6 else float('nan')

        # Pixel span is now a second, independent distance estimate. Small tags
        # are still published; trust is decided by quality and temporal gates.
        z_by_span = self.estimate_z_by_span(span_x)

        detection_stamp_s = self.stamp_to_seconds(msg.header.stamp)
        selected_depth = self.select_depth_frame_for_detection(detection_stamp_s)
        if selected_depth is None:
            selected_depth_m = None
            selected_depth_stamp = None
            selected_depth_stamp_s = float('nan')
            selected_depth_encoding = None
            selected_depth_frame_id = ''
        else:
            selected_depth_stamp = selected_depth.get('stamp')
            selected_depth_stamp_s = float(selected_depth.get('stamp_s', float('nan')))
            selected_depth_encoding = selected_depth.get('encoding')
            selected_depth_frame_id = selected_depth.get('frame_id')

            # Compatible with older buffer entries, but new entries store raw Image.
            if selected_depth.get('depth_m') is not None:
                selected_depth_m = selected_depth.get('depth_m')
            else:
                selected_depth_msg = selected_depth.get('msg')
                selected_depth_m = self.depth_msg_to_m(selected_depth_msg)

        Z, valid_pixels, total_pixels, valid_ratio = self.get_median_depth(u, v, selected_depth_m)
        valid = Z is not None

        k = self.latest_camera_info.k
        fx = float(k[0])
        fy = float(k[4])
        cx = float(k[2])
        cy = float(k[5])

        X_body_image = float('nan')
        u_error_body_image = float('nan')

        if valid:
            # 针孔相机反投影公式。
            X = (u - cx) * Z / fx
            Y = (v - cy) * Z / fy

            # Camera X is not chassis-center X. The rigid correction below was
            # fitted from symmetric +/-0.20 m samples at 0.8, 1.5, 2.5 and 4 m.
            X_reference = self.body_reference_x(Z)
            X_body_image = X - X_reference
            X_body = -X_body_image
            u_reference = self.body_reference_u(Z, fx, cx)
            u_error_body_image = float(u) - float(u_reference)
            u_error_body = -u_error_body_image

            height_error_m = Y
            ground_range_m = math.sqrt(X * X + Z * Z)
            range_3d_m = math.sqrt(X * X + Y * Y + Z * Z)

            # 新逻辑：距离阶段由真实深度 Z 判断，横向阶段由真实 X 判断。
            distance_stage_by_z = self.get_distance_stage_by_z(Z)
            lateral_stage_by_x = self.get_lateral_stage_by_x(X_body)
            lateral_control_zone_by_xz = self.get_lateral_control_zone_by_xz(X_body, distance_stage_by_z)
            lateral_control_hint = self.get_lateral_control_hint(X_body, distance_stage_by_z, lateral_control_zone_by_xz)

            abs_x = abs(X_body)
            arrived_z_ok = distance_stage_by_z == 'ARRIVED'
            arrived_x_ok = abs_x <= self.arrived_x_limit_m
            arrived_xy_ok = arrived_z_ok and arrived_x_ok
            need_back_to_final_align = arrived_z_ok and (not arrived_x_ok)
        else:
            X = float('nan')
            X_reference = float('nan')
            X_body = float('nan')
            Y = float('nan')
            Z = float('nan')
            z_for_reference = z_by_span
            u_reference = self.body_reference_u(z_for_reference, fx, cx)
            u_error_body = float(u) - float(u_reference) if np.isfinite(u_reference) else float('nan')
            height_error_m = float('nan')
            ground_range_m = float('nan')
            range_3d_m = float('nan')
            distance_stage_by_z = 'DEPTH_INVALID'
            lateral_stage_by_x = 'UNKNOWN'
            lateral_control_zone_by_xz = 'UNKNOWN'
            lateral_control_hint = 'NO_VALID_DEPTH_STOP_OR_SEARCH'
            abs_x = float('nan')
            arrived_z_ok = False
            arrived_x_ok = False
            arrived_xy_ok = False
            need_back_to_final_align = False

        depth_stamp_s = selected_depth_stamp_s
        if np.isfinite(detection_stamp_s) and np.isfinite(depth_stamp_s):
            rgb_depth_dt_s = abs(detection_stamp_s - depth_stamp_s)
        else:
            rgb_depth_dt_s = float('inf')

        if valid and np.isfinite(z_by_span) and int(chosen_id) != 0:
            depth_crosscheck_tolerance_m = max(
                self.control_depth_abs_tolerance_m,
                self.control_depth_rel_tolerance * float(z_by_span),
            )
            depth_2d_3d_delta_m = abs(float(Z) - float(z_by_span))
            depth_crosscheck_ok = depth_2d_3d_delta_m <= depth_crosscheck_tolerance_m
        else:
            depth_crosscheck_tolerance_m = float('nan')
            depth_2d_3d_delta_m = float('nan')
            depth_crosscheck_ok = bool(valid and int(chosen_id) == 0)

        raw_quality_ok = bool(
            valid
            and np.isfinite(X_body)
            and np.isfinite(Z)
            and valid_ratio >= self.control_min_valid_ratio
            and rgb_depth_dt_s <= self.control_max_rgb_depth_dt_s
            and True  # V16C2: span-depth crosscheck is debug-only, not control gate
        )
        if not valid:
            raw_quality_reason = 'depth_invalid'
        elif valid_ratio < self.control_min_valid_ratio:
            raw_quality_reason = 'valid_ratio_low'
        elif rgb_depth_dt_s > self.control_max_rgb_depth_dt_s:
            raw_quality_reason = 'rgb_depth_time_mismatch'
        elif False and (not depth_crosscheck_ok):  # V16C: span-depth crosscheck debug-only
            raw_quality_reason = 'depth_disagrees_with_span'
        else:
            raw_quality_reason = 'raw_quality_ok'

        control_usable, stable_control, control_reason = self.update_control_history(
            {
                'id': int(chosen_id),
                'u': float(u),
                'x_body': float(X_body),
                'z': float(Z),
                'raw_quality_reason': raw_quality_reason,
            },
            raw_quality_ok,
        )
        if stable_control is None:
            stable_x_body = float('nan')
            stable_z = float('nan')
            stable_u = float('nan')
            stable_z_range_m = float('nan')
            stable_x_range_m = float('nan')
            stable_u_range_px = float('nan')
            stable_frames = 0
        else:
            stable_x_body = float(stable_control['x_body'])
            stable_z = float(stable_control['z'])
            stable_u = float(stable_control['u'])
            stable_z_range_m = float(stable_control['z_range_m'])
            stable_x_range_m = float(stable_control['x_range_m'])
            stable_u_range_px = float(stable_control['u_range_px'])
            stable_frames = int(stable_control['frames'])

        # 缓存当前目标几何信息，供轻量障碍物检测做 target docking exclusion。
        self.update_latest_target_for_obstacle(chosen_id, u, v, span_x, span_y, Z, valid)

        depth_h = int(selected_depth_m.shape[0]) if selected_depth_m is not None else 0
        depth_w = int(selected_depth_m.shape[1]) if selected_depth_m is not None else 0


        # Step12: 近距离 AprilTag 视觉判别。
        # 目的：把“近距离目标仍在画面中，但 3D/深度不稳定”的情况单独标出来，
        # 避免状态机误判为真正丢目标，进而触发 REACQUIRE / 后退 / 原地乱转。
        z_for_u_reference = float(Z) if valid and np.isfinite(Z) else float(z_by_span)
        dynamic_u_reference = self.body_reference_u(z_for_u_reference, fx, cx)
        try:
            image_center_u = (
                float(dynamic_u_reference)
                if np.isfinite(dynamic_u_reference)
                else (float(depth_w) * 0.5)
            )
        except Exception:
            image_center_u = float(depth_w) * 0.5

        if np.isfinite(z_for_u_reference) and z_for_u_reference > 0.05:
            body_center_deadband_px = max(
                20.0,
                min(60.0, float(fx) * self.x_deadband_m / z_for_u_reference),
            )
        else:
            body_center_deadband_px = 60.0

        try:
            docking_u_error_px = float(u) - float(image_center_u)
        except Exception:
            docking_u_error_px = float('nan')

        docking_span_close = (
            bool(self.docking_visual_enable)
            and np.isfinite(span_x)
            and float(span_x) >= float(self.docking_visual_close_span_px)
        )
        docking_span_confirm = (
            bool(self.docking_visual_enable)
            and np.isfinite(span_x)
            and float(span_x) >= float(self.docking_visual_confirm_span_px)
        )
        docking_z_close = (
            bool(self.docking_visual_enable)
            and bool(valid)
            and np.isfinite(Z)
            and float(Z) <= float(self.docking_visual_close_z_m)
        )
        docking_z_confirm = (
            bool(self.docking_visual_enable)
            and bool(valid)
            and np.isfinite(Z)
            and float(Z) <= float(self.docking_visual_confirm_z_m)
        )
        docking_visual_close_visible = bool(docking_span_close or docking_z_close)
        docking_visual_center_ok = (
            docking_visual_close_visible
            and np.isfinite(docking_u_error_px)
            and abs(float(docking_u_error_px)) <= float(body_center_deadband_px)
        )
        docking_visual_confirm_ready = bool(
            docking_visual_close_visible
            and docking_visual_center_ok
            and (docking_z_confirm or docking_span_confirm)
        )

        if not docking_visual_close_visible:
            docking_visual_state = 'NORMAL_TRACKING'
        elif docking_visual_confirm_ready:
            docking_visual_state = 'DOCKING_CLOSE_CENTER_OK'
        elif docking_visual_center_ok:
            docking_visual_state = 'DOCKING_CLOSE_CENTER_NOT_READY'
        elif np.isfinite(docking_u_error_px) and docking_u_error_px > 0:
            docking_visual_state = 'DOCKING_CLOSE_OFFCENTER_RIGHT'
        else:
            docking_visual_state = 'DOCKING_CLOSE_OFFCENTER_LEFT'

        # 组装输出 JSON。
        # 注意：这里已经不再输出 phase_by_span。
        # span_x 只保留为观测字段，真正距离阶段是 distance_stage_by_z。
        data = {
            'id': int(chosen_id),
            'target_id': int(self.target_id),
            'active_target_id': int(self.target_id),
            'allowed_target_ids': sorted(self.allowed_target_ids) if self.allowed_target_ids is not None else 'ALL',

            # AprilTag 图像观测信息。
            'u': float(u),
            'v': float(v),
            'span_x': float(span_x),
            'span_y': float(span_y),
            'area_px': float(area_px),
            'span_ratio': float(span_ratio),
            'span_x_usage': 'independent_2d_distance_crosscheck',

            # Step12: 近距离 AprilTag 对接视觉门控字段。
            'docking_visual_state': docking_visual_state,
            'docking_visual_close_visible': bool(docking_visual_close_visible),
            'docking_visual_center_ok': bool(docking_visual_center_ok),
            'docking_visual_confirm_ready': bool(docking_visual_confirm_ready),
            'docking_visual_u_error_px': float(docking_u_error_px),
            'docking_visual_center_deadband_px': float(body_center_deadband_px),
            'docking_visual_close_span_px': float(self.docking_visual_close_span_px),
            'docking_visual_confirm_span_px': float(self.docking_visual_confirm_span_px),

            # Camera coordinates plus calibrated chassis-center coordinates.
            'x': float(X),
            'x_camera': float(X),
            'x_reference': float(X_reference),
            'x_body': float(X_body),
            'x_body_image_sign': float(X_body_image),
            'y': float(Y),
            'z': float(Z),
            'z_by_span': float(z_by_span),
            'u_reference': float(u_reference),
            'u_error_body': float(u_error_body),
            'u_error_image_px': float(u_error_body_image),

            # Only these stable fields may drive chassis control.
            'control_usable': bool(control_usable),
            'control_reason': str(control_reason),
            'raw_quality_ok': bool(raw_quality_ok),
            'raw_quality_reason': str(raw_quality_reason),
            'stable_x_body': float(stable_x_body),
            'stable_z': float(stable_z),
            'stable_u': float(stable_u),
            'stable_frames': int(stable_frames),
            'stable_z_range_m': float(stable_z_range_m),
            'stable_x_range_m': float(stable_x_range_m),
            'stable_u_range_px': float(stable_u_range_px),

            # 新距离/横向判断字段。
            'distance_stage_by_z': distance_stage_by_z,
            'lateral_stage_by_x': lateral_stage_by_x,

            # 第二类横向视野边界标定后新增的分阶段横向控制提示字段。
            # 这些字段只给状态机参考，不在本节点直接控制底盘。
            'abs_x_m': float(abs_x),
            'lateral_control_zone_by_xz': lateral_control_zone_by_xz,
            'lateral_control_hint': lateral_control_hint,
            'arrived_z_ok': bool(arrived_z_ok),
            'arrived_x_ok': bool(arrived_x_ok),
            'arrived_xy_ok': bool(arrived_xy_ok),
            'need_back_to_final_align': bool(need_back_to_final_align),
            'final_align_back_target_z_m': float(self.final_align_back_target_z_m),

            # 辅助距离指标。
            'height_error_m': float(height_error_m),
            'ground_range_m': float(ground_range_m),
            'range_3d_m': float(range_3d_m),

            # 相机内参。
            'fx': fx,
            'fy': fy,
            'cx': cx,
            'cy': cy,

            # depth 有效性。
            'valid': bool(valid),
            'valid_pixels': int(valid_pixels),
            'total_pixels': int(total_pixels),
            'valid_ratio': float(valid_ratio),
            'rgb_depth_dt_s': float(rgb_depth_dt_s),
            'depth_match_max_dt_s': float(self.depth_match_max_dt_s),
            'depth_buffer_size': int(len(self.depth_buffer)),
            'depth_buffer_capacity': int(max(3, int(self.depth_buffer_size))),
            'depth_match_source': 'buffer_closest',
            'detection_stamp_s': float(detection_stamp_s),
            'selected_depth_stamp_s': float(depth_stamp_s),
            'depth_2d_3d_delta_m': float(depth_2d_3d_delta_m),
            'depth_crosscheck_tolerance_m': float(depth_crosscheck_tolerance_m),
            'depth_crosscheck_ok': bool(depth_crosscheck_ok),
            'motion_quiet_until': float(self.motion_quiet_until),
            'motion_quiet_remaining_s': float(max(0.0, self.motion_quiet_until - time.time())),
            'last_motion_cmd': str(self.last_motion_cmd),
            'motion_active': bool(self.motion_active),
            'last_motion_stop_time': float(self.last_motion_stop_time),
            'imu_gate_enable': bool(self.imu_gate_enable),
            'imu_stationary': bool(self.latest_imu_report.get('stationary', False)),
            'imu_reason': str(self.latest_imu_report.get('reason', 'no_camera_stationary_message')),
            'imu_msg_age_s': float(time.time() - self.latest_imu_stationary_msg_time) if self.latest_imu_stationary_msg_time > 0 else float('inf'),
            'imu_gyro_rms': float(self.latest_imu_report.get('gyro_rms', float('nan'))),
            'imu_gyro_max': float(self.latest_imu_report.get('gyro_max', float('nan'))),
            'imu_acc_norm_std': float(self.latest_imu_report.get('acc_norm_std', float('nan'))),
            'imu_stable_duration_s': float(self.latest_imu_report.get('stable_duration_s', 0.0)),
            'window_radius': int(self.window_radius),

            # depth / camera_info 调试信息。
            'depth_encoding': selected_depth_encoding,
            'depth_frame_id': selected_depth_frame_id,
            'camera_info_frame_id': self.latest_camera_info.header.frame_id,
            'depth_width': depth_w,
            'depth_height': depth_h,

            # 阈值一并输出，方便调试时知道当前节点用的是什么阈值。
            'z_thresholds_m': {
                'z_max_work_m': self.z_max_work_m,
                'z_approach_m': self.z_approach_m,
                'z_buffer_m': self.z_buffer_m,
                'z_final_m': self.z_final_m,
                'z_too_close_m': self.z_too_close_m,
            },
            'x_deadband_m': self.x_deadband_m,
            'imu_gate_thresholds': {
                'min_settle_after_stop_s': self.control_settle_after_motion_s,
                'stationary_timeout_s': self.imu_stationary_timeout_s,
                'source_topic': self.camera_stationary_topic,
            },
            'body_center_calibration': {
                'x_reference_intercept_m': self.body_x_intercept_m,
                'x_reference_slope': self.body_x_slope,
                'formula': 'x_body=-(x_camera-(intercept+slope*z))',
                'image_sign_formula': 'x_body_image_sign=x_camera-(intercept+slope*z)',
            },
            'lateral_thresholds_m': {
                'x_deadband_m': self.x_deadband_m,
                'arrived_x_limit_m': self.arrived_x_limit_m,
                'final_align_x_limit_m': self.final_align_x_limit_m,
                'buffer_x_limit_m': self.buffer_x_limit_m,
                'approach_x_limit_m': self.approach_x_limit_m,
                'search_x_limit_m': self.search_x_limit_m,
                'final_align_back_target_z_m': self.final_align_back_target_z_m,
            },

            'stamp': time.time(),
        }

        msg_out = String()
        msg_out.data = json.dumps(data, ensure_ascii=False)
        self.pub.publish(msg_out)

        now = time.time()
        if now - self.last_print_time >= self.print_interval:
            self.last_print_time = now
            if valid:
                self.get_logger().info(
                    f'id={chosen_id}, u={u:.1f}, v={v:.1f}, '
                    f'span_x={span_x:.1f}(observe_only), '
                    f'Xcam={X:.3f} m, Xbody={X_body:.3f} m, Y={Y:.3f} m, Z={Z:.3f} m, '
                    f'distance_stage_by_z={distance_stage_by_z}, '
                    f'lateral_stage_by_x={lateral_stage_by_x}, '
                    f'lateral_control_zone={lateral_control_zone_by_xz}, '
                    f'need_back={need_back_to_final_align}, '
                    f'valid_ratio={valid_ratio:.2f}, '
                    f'control_usable={control_usable}, reason={control_reason}, '
                    f'rgb_depth_dt={rgb_depth_dt_s:.3f}s, '
                    f'depth={depth_w}x{depth_h} {selected_depth_encoding}, '
                    f'frame={selected_depth_frame_id}'
                )
            else:
                self.get_logger().warn(
                    f'id={chosen_id}, u={u:.1f}, v={v:.1f}, '
                    f'span_x={span_x:.1f}(observe_only), depth invalid, '
                    f'valid_pixels={valid_pixels}/{total_pixels}, '
                    f'valid_ratio={valid_ratio:.2f}'
                )


def main(args=None):
    """
    【函数作用：ROS2 节点入口函数】

    初始化 rclpy，创建节点，持续 spin，Ctrl+C 后安全退出。
    """
    rclpy.init(args=args)
    node = Target3DMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
