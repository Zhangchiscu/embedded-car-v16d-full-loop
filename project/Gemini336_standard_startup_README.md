# Gemini 336 标准启动流程 README

> **中文批注：本文件的功能与基本思路**
>
> 本文件用于统一队伍在 RDK X5 上启动 Gemini 336、AprilTag 识别和三维坐标输出的标准流程，避免不同成员使用不同命令导致话题不一致、RGB-Depth 未对齐、旧双目节点误启动等问题。
>
> 当前系统已验证：
>
> ```text
> 1. Orbbec ROS2 wrapper 已跑通；
> 2. Gemini 336 可以发布 RGB、Depth、CameraInfo；
> 3. 使用 depth_registration:=true + align_target_stream:=COLOR 后，/camera/depth/image_raw 已对齐到 RGB；
> 4. /camera/color/image_raw 与 /camera/depth/image_raw 均为 1280×720；
> 5. Depth 编码为 16UC1，raw 值按毫米使用，计算三维坐标前需 /1000 转为米；
> 6. AprilTag 节点已能从 Gemini RGB 图像中输出 /detections；
> 7. gemini_tag_3d_monitor.py 已能基于 /detections + aligned depth + camera_info 输出 /target_3d。
> ```
>
> 基本思路：
>
> ```text
> Gemini 336
> → Orbbec ROS2 wrapper
> → /camera/color/image_raw
> → apriltag_ros
> → /detections
> → gemini_tag_3d_monitor.py
> → /target_3d
> ```
>
> 后续所有涉及 RGB 与 Depth 融合、AprilTag 三维坐标、抓取物三维定位的流程，都必须保证相机启动时开启：
>
> ```text
> depth_registration:=true
> align_target_stream:=COLOR
> ```
>
> 否则 RGB 像素坐标和 Depth 像素坐标可能不对应，三维坐标会错误。

---

## 1. 每个新终端必须先加载 ROS2 环境，每个新终端必须先加载 ROS2 环境，每个新终端必须先加载 ROS2 环境（重要的事情说三遍！！！）

每开一个新终端，都先执行：

```bash
source /opt/ros/humble/setup.bash
```

如果需要使用团队已有工作空间中的 AprilTag 或其他包，再追加：

```bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true
```

如果没有执行 `source /opt/ros/humble/setup.bash`，可能会出现：

```text
ros2: 未找到命令
```

---

## 2. 终端 1：启动 Gemini 336 相机

打开第 1 个终端，执行：

```bash
source /opt/ros/humble/setup.bash

ros2 launch orbbec_camera gemini_330_series.launch.py \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false
```

这个终端会持续运行，不要关闭。

关键参数：

```text
depth_registration:=true
```

开启 RGB-Depth 对齐。

```text
align_target_stream:=COLOR
```

将 Depth 对齐到 Color/RGB 图像坐标系。

```text
enable_point_cloud:=false
enable_colored_point_cloud:=false
```

关闭点云，降低 RDK X5 负载。当前阶段优先使用 RGB + Depth + CameraInfo，不需要长时间开启点云。

---

## 3. 终端 2：检查相机话题

打开第 2 个终端，执行：

```bash
source /opt/ros/humble/setup.bash

ros2 topic list | grep camera
```

正常应看到类似：

```text
/camera/color/camera_info
/camera/color/image_raw
/camera/color/image_raw/compressed
/camera/color/image_raw/theora
/camera/color/metadata
/camera/depth/camera_info
/camera/depth/image_raw
/camera/depth/image_raw/compressedDepth
/camera/depth/metadata
/camera/depth_filter_status
/camera/device_status
```

项目第一阶段重点关注：

```text
/camera/color/image_raw
/camera/color/camera_info
/camera/depth/image_raw
/camera/depth/camera_info
```

---

## 4. 检查 RGB 与 Depth 是否对齐

执行：

```bash
timeout 5 ros2 topic echo /camera/color/camera_info --once | grep -E "height:|width:|frame_id:"
```

理想输出类似：

```text
frame_id: camera_color_optical_frame
height: 720
width: 1280
height: 0
width: 0
```

后面的 `height: 0 / width: 0` 是 ROI 字段，不是图像分辨率，不用管。

再执行：

```bash
timeout 5 ros2 topic echo /camera/depth/image_raw --once | grep -E "height:|width:|encoding:|frame_id:"
```

理想输出类似：

```text
frame_id: camera_color_optical_frame
height: 720
width: 1280
encoding: 16UC1
```

再执行：

```bash
timeout 5 ros2 topic echo /camera/depth/camera_info --once | grep -E "height:|width:|frame_id:"
```

理想输出类似：

```text
frame_id: camera_color_optical_frame
height: 720
width: 1280
height: 0
width: 0
```

判定标准：

```text
如果 RGB 和 Depth 都是：
width: 1280
height: 720
frame_id: camera_color_optical_frame

则说明 /camera/depth/image_raw 已经对齐到 RGB。
```

---

## 5. 检查 RGB 与 Depth 帧率

查看 RGB 帧率：

```bash
ros2 topic hz /camera/color/image_raw
```

看够后按 `Ctrl + C` 退出。

查看 Depth 帧率：

```bash
ros2 topic hz /camera/depth/image_raw
```

判断标准：

```text
15 Hz 以上：可用
25–30 Hz：较好
长期无输出：检查相机节点是否仍在运行
```

---

## 6. 查看 RGB 与 Depth 图像

如果安装了 rqt_image_view，可以执行：

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view
```

打开窗口后，选择：

```text
/camera/color/image_raw
```

查看 RGB。

再选择：

```text
/camera/depth/image_raw
```

查看 Depth。

注意：Depth 是 16UC1 深度图，不是普通灰度图片。直接看可能出现黑白块状或伪彩色效果不直观，这不代表深度数据错误。

---

## 7. 终端 3：启动 AprilTag 识别节点

打开第 3 个终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.108 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/camera/color/image_raw \
  -r /camera_info:=/camera/color/camera_info
```

参数说明：

```text
-p family:=36h11
```

使用 AprilTag 36h11 家族。

```text
-p size:=0.12
```

AprilTag 边长为 0.12 m，即 12 cm。

如果实际 Tag 边长不是 12 cm，需要修改为真实值：

```text
10 cm → -p size:=0.10
15 cm → -p size:=0.15
```

重映射说明：

```text
-r /image_rect:=/camera/color/image_raw
-r /camera_info:=/camera/color/camera_info
```

将 AprilTag 节点输入图像和相机内参重映射到 Gemini 336 的 RGB 话题。

---

## 8. 检查 AprilTag 检测结果

在第 2 个终端执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 topic list | grep detection
```

应看到：

```text
/detections
```

查看检测结果：

```bash
ros2 topic echo /detections
```

如果 AprilTag 位于画面中，并且光照、距离、角度合适，终端应输出检测信息。

看够后按 `Ctrl + C` 退出 echo。

---

## 9. 终端 4：启动 AprilTag 三维坐标节点

打开第 4 个终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 ~/gemini_tag_3d_monitor.py
```

该节点功能：

```text
订阅 /detections
订阅 /camera/depth/image_raw
订阅 /camera/depth/camera_info
发布 /target_3d
```

它会将 AprilTag 中心点像素坐标与对齐后的 Depth 数据结合，计算相机光学坐标系下的三维坐标。

---

## 10. 终端 5：查看 /target_3d 输出

打开第 5 个终端，执行：

```bash
source /opt/ros/humble/setup.bash

ros2 topic echo /target_3d
```

如果成功，应看到类似：

```text
header:
  frame_id: camera_color_optical_frame
point:
  x: ...
  y: ...
  z: ...
```

坐标含义：

```text
X：相机画面右侧为正
Y：相机画面下方为正
Z：相机正前方为正
```

验证方法：

```text
Tag 放画面中间 → X 接近 0
Tag 向右移动 → X 增大
Tag 向左移动 → X 变负
Tag 靠近相机 → Z 变小
Tag 远离相机 → Z 变大
```

---

## 11. Depth 数据处理规则

当前 `/camera/depth/image_raw` 为：

```text
encoding: 16UC1
```

因此程序中读取 depth 时应使用：

```python
depth_raw = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
depth_m = depth_raw.astype(np.float32) / 1000.0
```

不要使用：

```python
desired_encoding='32FC1'
```

因为当前不是 32FC1。

---

## 12. ROI 取深度原则

不要直接取单点：

```python
Z = depth[v, u]
```

应以 AprilTag 中心点为中心取小窗口：

```text
取 15×15、21×21 或 31×31 ROI；
过滤 0 值；
过滤 NaN / inf；
过滤异常值；
取中位数；
valid_ratio 太低则判定深度无效。
```

建议阈值：

```text
valid_ratio < 0.2：不可信
valid_ratio 0.2–0.5：谨慎使用
valid_ratio > 0.5：较可信
```

---

## 13.！！！！！！！！！！！ 推荐完整启动顺序

### 终端 1：相机

```bash
source /opt/ros/humble/setup.bash

ros2 launch orbbec_camera gemini_330_series.launch.py \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false
```

### 终端 2：检查话题

```bash
source /opt/ros/humble/setup.bash

ros2 topic list | grep camera
```

### 终端 3：AprilTag

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.108 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/camera/color/image_raw \
  -r /camera_info:=/camera/color/camera_info
```

### 终端 4：三维定位

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 ~/gemini_tag_3d_monitor.py
```

### 终端 5：查看三维坐标

```bash
source /opt/ros/humble/setup.bash

ros2 topic echo /target_3d
```

---

## 14. 当前阶段不要运行的旧节点

Gemini 336 是 RGB-D 相机，不是旧的 side-by-side 左右拼接双目相机。

因此不要再作为主链路运行：

```text
stereo_camera_ros_node.py
stereo_depth_node.py
```

原因：

```text
旧 stereo_camera_ros_node.py 假设 /dev/video0 是左右拼接 RGB 图；
Gemini 336 的 /dev/video0 是 Depth；
Gemini 336 的 RGB 来自 Orbbec wrapper 的 /camera/color/image_raw；
Gemini 336 已经直接输出 aligned depth，不需要旧 StereoSGBM 节点手算 depth。
```

---

## 15. 接状态机和底盘前的最低验收标准

在接小车底盘前，必须确认：

```text
1. /camera/color/image_raw 正常；
2. /camera/depth/image_raw 为 1280×720、16UC1、camera_color_optical_frame；
3. /detections 能稳定输出；
4. /target_3d 能稳定输出；
5. Tag 前后移动时 Z 正确变化；
6. Tag 左右移动时 X 正确变化；
7. 静止 10 秒时 X/Y/Z 波动较小；
8. 30/40/50 cm 测距偏差在可接受范围内。
```

目前实测中心深度误差约为 1–2 cm，已满足近距离感知和粗定位需求。

---

## 16. 一句话总结

```text
标准启动流程为：先用 Orbbec wrapper 以 depth_registration:=true、align_target_stream:=COLOR 启动 Gemini 336；再将 apriltag_ros 输入重映射到 /camera/color/image_raw 和 /camera/color/camera_info；最后运行 gemini_tag_3d_monitor.py，将 /detections 与对齐后的 /camera/depth/image_raw 融合，发布 AprilTag 的三维坐标 /target_3d。
```
