#!/usr/bin/env bash
set +e

SESSION=camera_only_test
VISION_DIR=/home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo "========== START V16D FIXED-RES NO-IMU RGBD PERCEPTION STACK =========="

pkill -9 -f "main_state_target3d.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node_SH.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node" 2>/dev/null || true

tmux kill-session -t "$SESSION" 2>/dev/null || true

pkill -9 -f "gemini_330_series.launch.py" 2>/dev/null || true
pkill -9 -f "orbbec_camera" 2>/dev/null || true
pkill -9 -f "component_container.*camera" 2>/dev/null || true
pkill -9 -f "rgbd_pair_gate" 2>/dev/null || true
pkill -9 -f "apriltag_node" 2>/dev/null || true
pkill -9 -f "apriltag_ros" 2>/dev/null || true
pkill -9 -f "target_3d_monitor.py" 2>/dev/null || true
pkill -9 -f "imu_stationary_node.py" 2>/dev/null || true

sleep 2

tmux new-session -d -s "$SESSION" -n 1_camera \
"bash -lc '
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [1_camera] Start Gemini 336 V16D fixed-res no-imu

ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_gyro:=false \
  enable_accel:=false \
  enable_sync_output_accel_gyro:=false \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false \
  color_width:=1280 \
  color_height:=720 \
  color_fps:=15 \
  depth_width:=848 \
  depth_height:=480 \
  depth_fps:=15

exec bash
'"

sleep 12

tmux new-window -t "$SESSION" -n 2_rgbd_v3 \
"bash -lc '
cd /home/sunrise/project/vision
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [2_rgbd_v3] Start rgbd_pair_gate_v3.py
PYTHONUNBUFFERED=1 python3 rgbd_pair_gate_v3.py
exec bash
'"

sleep 2

tmux new-window -t "$SESSION" -n 3_apriltag_rgbd \
"bash -lc '
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [3_apriltag_rgbd] Start apriltag_ros from rgbd_pair color

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.108 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/camera/rgbd_pair/color/image_raw \
  -r /camera_info:=/camera/rgbd_pair/color/camera_info \
  -r image_rect:=/camera/rgbd_pair/color/image_raw \
  -r camera_info:=/camera/rgbd_pair/color/camera_info

exec bash
'"

sleep 2

tmux new-window -t "$SESSION" -n 5_target3d_rgbd \
"bash -lc '
cd /home/sunrise/project/vision
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [5_target3d_rgbd] Start target_3d_monitor.py V16D imu_gate_disabled stable_frames=3

PYTHONUNBUFFERED=1 python3 target_3d_monitor.py --ros-args \
  -p detections_topic:=/detections \
  -p depth_topic:=/camera/rgbd_pair/depth/image_raw \
  -p camera_info_topic:=/camera/rgbd_pair/color/camera_info \
  -p output_topic:=/target_3d \
  -p target_select_topic:=/target_3d_target_id \
  -p camera_stationary_topic:=/camera_stationary \
  -p imu_gate_enable:=false \
  -p control_stable_frames:=3 \
  -p control_history_size:=8 \
  -p control_history_max_age_s:=5.0

exec bash
'"

sleep 1

ros2 daemon stop 2>/dev/null || true
pkill -9 -f "_ros2_daemon" 2>/dev/null || true
sleep 1
ros2 daemon start 2>/dev/null || true
sleep 2

echo "========== graph =========="
ros2 node list | grep -E "camera|rgbd|apriltag|target_3d|imu" || true
tmux list-windows -t "$SESSION" || true

echo "========== DONE V16D =========="
