# Gemini 336 / AprilTag / target_3d 三维定位标准启动 README

## 一、文件功能说明

本 README 用于记录当前已经验证成功的标准启动流程。

目标是从零启动以下链路：

```text
Gemini 336 相机
→ camera_info 时间戳同步转发
→ AprilTag 二维识别
→ target_3d_monitor.py 三维定位
→ /target_3d 输出 X / Y / Z / 距离阶段 / 横向阶段 / 对齐提示
```

当前链路适用于：

```text
1. Orbbec Gemini 336 / Gemini 330 系列相机；
2. ROS2 Humble；
3. AprilTag 36h11；
4. RGB-Depth 已开启对齐；
5. target_3d_monitor.py 已更新为横向标定后的新版；
6. AprilTag 黑色编码区域边长为 0.108 m。
```

注意：

```text
每个终端都必须重新 source ROS2 环境。
不要把所有命令放在一个终端里执行。
终端 1～4 都要保持运行，不要关闭。
```

---

## 二、启动顺序总览

必须按以下顺序启动：

```text
终端 0：清理 ROS2 daemon，防止 ros2 topic echo 报 !rclpy.ok()
终端 1：启动 Gemini 336 相机
终端 2：启动 camera_info 同步转发
终端 3：启动 AprilTag 节点
终端 4：启动 target_3d_monitor.py 三维定位节点
终端 5：检查 /detections 和 /target_3d 输出
```

核心原则：

```text
相机先跑；
camera_info_sync 再跑；
AprilTag 再跑；
target_3d_monitor.py 最后跑。
```

---

## 三、终端 0：清理 ROS2 daemon

用途：

```text
清理 ROS2 CLI 守护进程，避免 ros2 topic echo / ros2 topic list 出现：
xmlrpc.client.Fault: <Fault 1: "<class 'RuntimeError'>:!rclpy.ok()">
```

打开一个终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 daemon stop || true
pkill -f ros2cli.daemon || true
sleep 2
ros2 daemon start
ros2 daemon status
```

看到：

```text
The daemon is running
```

说明正常。

---

## 四、终端 1：启动 Gemini 336 相机

打开新终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 launch orbbec_camera gemini_330_series.launch.py \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false
```

这个终端不要关闭。

参数含义：

```text
depth_registration:=true
    开启 RGB-Depth 对齐。

align_target_stream:=COLOR
    将 depth 对齐到 RGB 彩色图坐标系。

enable_point_cloud:=false
enable_colored_point_cloud:=false
    暂时关闭点云，降低开发板负担。
```

启动后等待 5～10 秒，再进行后续步骤。

---

## 五、检查相机话题是否正常

另开检查终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 topic list | grep camera
```

至少应该看到：

```text
/camera/color/image_raw
/camera/color/camera_info
/camera/depth/image_raw
/camera/depth/camera_info
```

检查 RGB 图像频率：

```bash
timeout 10 ros2 topic hz /camera/color/image_raw
```

检查 Depth 图像频率：

```bash
timeout 10 ros2 topic hz /camera/depth/image_raw
```

正常情况下频率大约接近：

```text
28～30 Hz
```

检查 depth 是否已经对齐到 color：

```bash
timeout 5 ros2 topic echo /camera/depth/image_raw --once | grep -E "height:|width:|encoding:|frame_id:"
```

正常应类似：

```text
frame_id: camera_color_optical_frame
height: 720
width: 1280
encoding: 16UC1
```

如果 depth 是 `848x480`，说明没有成功对齐到 RGB，不要继续运行后续节点。

---

## 六、终端 2：启动 camera_info 同步转发

用途：

```text
解决 apriltag_ros 可能出现的 image_raw 和 camera_info 时间戳不同步问题。
```

如果直接使用：

```text
/camera/color/camera_info
```

AprilTag 可能报：

```text
Topics '/camera/color/image_raw' and '/camera/color/camera_info'
do not appear to be synchronized
```

因此当前标准流程统一使用同步后的：

```text
/camera/color/camera_info_sync
```

打开新终端，执行：

```bash
cd /home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 sync_camera_info_to_image.py
```

这个终端不要关闭。

检查是否正常发布：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 topic list | grep camera_info_sync
timeout 10 ros2 topic hz /camera/color/camera_info_sync
```

正常应看到：

```text
/camera/color/camera_info_sync
average rate: 约 28～30 Hz
```

---

## 七、终端 3：启动 AprilTag 节点

打开新终端，执行：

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
  -r /camera_info:=/camera/color/camera_info_sync
```

这个终端不要关闭。

关键注意：

```text
1. camera_info 必须重映射到 /camera/color/camera_info_sync；
2. 不要再使用 /camera/color/camera_info；
3. size:=0.108 表示 AprilTag 黑色编码区域边长为 0.108 m；
4. 不是整张纸的边长，也不是外部支架的边长。
```

---

## 八、检查 AprilTag 是否输出 /detections

在检查终端执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

timeout 5 ros2 topic echo /detections --once
```

如果正常，会看到类似：

```text
header:
  frame_id: camera_color_optical_frame
detections:
- family: tag36h11
  id: 2
  centre:
    x: ...
    y: ...
  corners:
    ...
```

也可以检查频率：

```bash
timeout 10 ros2 topic hz /detections
```

如果没有输出，先不要继续。检查：

```text
1. AprilTag 是否在 RGB 画面中；
2. AprilTag 是否太远、太斜或被遮挡；
3. AprilTag 黑色编码边长是否确实是 0.108 m；
4. 终端 2 的 camera_info_sync 是否还在运行；
5. AprilTag 启动命令是否用了 /camera/color/camera_info_sync。
```

---

## 九、终端 4：启动 target_3d_monitor.py 三维定位节点

打开新终端，执行：

```bash
cd /home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 target_3d_monitor.py
```

正常启动后应看到类似：

```text
Target3DMonitor started for Gemini 336 aligned depth...
```

如果目标在画面中，并且 AprilTag 能识别，终端会持续输出类似：

```text
id=2, u=..., v=..., span_x=...(observe_only),
X=... m, Y=... m, Z=... m,
distance_stage_by_z=FINAL_ALIGN,
lateral_stage_by_x=CENTER,
lateral_control_zone=FINAL_ALIGN_READY_TO_FORWARD,
need_back=False,
valid_ratio=1.00,
depth=1280x720 16UC1,
frame=camera_color_optical_frame
```

---

## 十、检查 /target_3d 是否正常输出

在检查终端执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

timeout 5 ros2 topic echo /target_3d --once
```

如果输出类似：

```text
data: '{"id": 2, "target_id": 2, "u": ..., "v": ..., "x": ..., "z": ...}'
```

说明 `/target_3d` 已经正常发布。

如果想看完整 JSON：

```bash
timeout 5 ros2 topic echo --full-length /target_3d --once
```

重点检查是否包含以下字段：

```text
x
y
z
valid
distance_stage_by_z
lateral_stage_by_x
lateral_control_zone_by_xz
lateral_control_hint
arrived_z_ok
arrived_x_ok
arrived_xy_ok
need_back_to_final_align
final_align_back_target_z_m
lateral_thresholds_m
```

这些字段存在，说明新版 `target_3d_monitor.py` 已生效。

---

## 十一、当前新版 target_3d_monitor.py 的字段解释

### 1. 基础三维坐标

```text
x：AprilTag 相对相机光心的横向偏差，右正左负
y：AprilTag 相对相机光心的竖向偏差，下正上负
z：AprilTag 相对相机的前向距离
```

### 2. 距离阶段

```text
Z > 4.20 m        → OUT_OF_RANGE
1.00 < Z ≤ 4.20  → APPROACH
0.55 < Z ≤ 1.00  → BUFFER
0.40 < Z ≤ 0.55  → FINAL_ALIGN
0.32 ≤ Z ≤ 0.40  → ARRIVED
Z < 0.32         → TOO_CLOSE
```

### 3. 横向阈值

```text
x_deadband_m          = 0.05
arrived_x_limit_m     = 0.05
final_align_x_limit_m = 0.12
buffer_x_limit_m      = 0.25
approach_x_limit_m    = 0.60
search_x_limit_m      = 1.00
```

### 4. 倒车恢复提示

当出现：

```text
0.32 ≤ Z ≤ 0.40
且 |X| > 0.05
```

说明：

```text
距离已经进入 ARRIVED 区，但横向没有对齐。
```

此时 `/target_3d` 会输出：

```text
need_back_to_final_align = true
final_align_back_target_z_m = 0.47
```

状态机应据此发布 `MICRO_BACKWARD`，倒回 `Z≈0.47 m`，再重新进入 FINAL_ALIGN 横向微调。

---

## 十二、常见问题处理

### 问题 1：ros2 topic echo 报 !rclpy.ok()

报错：

```text
xmlrpc.client.Fault: <Fault 1: "<class 'RuntimeError'>:!rclpy.ok()">
```

处理：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 daemon stop || true
pkill -f ros2cli.daemon || true
sleep 2
ros2 daemon start
ros2 daemon status
```

临时绕过 daemon：

```bash
ROS2CLI_DISABLE_DAEMON=1 timeout 5 ros2 topic echo /target_3d --once
```

---

### 问题 2：/detections 没有输出

优先检查：

```bash
ros2 topic list | grep -E "camera_info_sync|detections"
timeout 10 ros2 topic hz /camera/color/camera_info_sync
timeout 5 ros2 topic echo /detections --once
```

常见原因：

```text
1. AprilTag 不在画面内；
2. AprilTag 尺寸参数 size 不正确；
3. AprilTag 太斜或光照反光；
4. camera_info_sync 没启动；
5. AprilTag 节点仍然用了旧的 /camera/color/camera_info。
```

---

### 问题 3：/detections 有输出，但 /target_3d 没输出

检查：

```bash
ros2 topic list | grep -E "detections|target_3d|depth"
timeout 5 ros2 topic echo /camera/depth/image_raw --once | grep -E "height:|width:|encoding:|frame_id:"
```

正常 depth 应为：

```text
frame_id: camera_color_optical_frame
height: 720
width: 1280
encoding: 16UC1
```

如果 depth 没对齐，重新启动相机节点，并确认：

```text
depth_registration:=true
align_target_stream:=COLOR
```

---

## 十三、最短标准命令汇总

### 终端 1：相机

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 launch orbbec_camera gemini_330_series.launch.py \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false
```

### 终端 2：camera_info_sync

```bash
cd /home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 sync_camera_info_to_image.py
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
  -r /camera_info:=/camera/color/camera_info_sync
```

### 终端 4：target_3d_monitor.py

```bash
cd /home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 target_3d_monitor.py
```

### 检查输出

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

timeout 5 ros2 topic echo /detections --once
timeout 5 ros2 topic echo --full-length /target_3d --once
```

---

## 十四、最终判断标准

链路成功的标志：

```text
1. /camera/color/image_raw 有频率；
2. /camera/depth/image_raw 有频率，且是 1280x720；
3. /camera/color/camera_info_sync 有频率；
4. /detections 有 AprilTag 输出；
5. /target_3d 有 JSON 输出；
6. target_3d_monitor.py 终端显示 X / Z / distance_stage / lateral_control_zone；
7. /target_3d 中存在 need_back_to_final_align、arrived_xy_ok 等新版字段。
```

满足以上条件后，说明相机到三维定位链路已经完整运行。
