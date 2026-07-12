#!/usr/bin/env bash
set -e

SESSION=camera_only_test
VISION_DIR=/home/sunrise/project/vision

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo "========== START LOCKED V3 RGBD_PAIR PERCEPTION STACK =========="
echo "This script uses /camera/rgbd_pair/*, NOT /camera/color_sync/*."

echo "========== kill control nodes =========="
pkill -9 -f "main_state_target3d.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node_SH.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node" 2>/dev/null || true

echo "========== clean old perception =========="
tmux kill-session -t "$SESSION" 2>/dev/null || true

pkill -9 -f "gemini_330_series.launch.py" 2>/dev/null || true
pkill -9 -f "orbbec_camera" 2>/dev/null || true
pkill -9 -f "component_container.*camera" 2>/dev/null || true
pkill -9 -f "rgbd_pair_gate" 2>/dev/null || true
pkill -9 -f "sync_image_and_camera_info.py" 2>/dev/null || true
pkill -9 -f "apriltag_node" 2>/dev/null || true
pkill -9 -f "apriltag_ros" 2>/dev/null || true
pkill -9 -f "target_3d_monitor.py" 2>/dev/null || true
pkill -9 -f "imu_stationary_node.py" 2>/dev/null || true

sleep 4

echo "========== 1_camera: Orbbec alignment + IMU =========="
tmux new-session -d -s "$SESSION" -n 1_camera \
"bash -lc '
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [1_camera] Start Gemini 336 camera with alignment + IMU

ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_gyro:=true \
  enable_accel:=true \
  enable_sync_output_accel_gyro:=true \
  depth_registration:=true \
  align_target_stream:=COLOR \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false

exec bash
'"

sleep 18

echo "========== 2_rgbd_v3: forced RGB-D pair gate =========="
if [ ! -f "$VISION_DIR/rgbd_pair_gate_v3.py" ]; then
  echo "[FAIL] missing $VISION_DIR/rgbd_pair_gate_v3.py"
  exit 2
fi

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

sleep 5

echo "========== 3_apriltag_rgbd: AprilTag from rgbd_pair color =========="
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

sleep 3

echo "========== 4_imu_gate =========="
tmux new-window -t "$SESSION" -n 4_imu_gate \
"bash -lc '
cd /home/sunrise/project/vision
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [4_imu_gate] Start imu_stationary_node.py
PYTHONUNBUFFERED=1 python3 imu_stationary_node.py
exec bash
'"

sleep 4

echo "========== 5_target3d_rgbd: target_3d from rgbd_pair depth =========="
tmux new-window -t "$SESSION" -n 5_target3d_rgbd \
"bash -lc '
cd /home/sunrise/project/vision
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [5_target3d_rgbd] Start target_3d_monitor.py with rgbd_pair depth

PYTHONUNBUFFERED=1 python3 target_3d_monitor.py --ros-args \
  -p detections_topic:=/detections \
  -p depth_topic:=/camera/rgbd_pair/depth/image_raw \
  -p camera_info_topic:=/camera/rgbd_pair/color/camera_info \
  -p output_topic:=/target_3d \
  -p target_select_topic:=/target_3d_target_id \
  -p camera_stationary_topic:=/camera_stationary \
  -p imu_gate_enable:=true

exec bash
'"

sleep 10

echo "========== graph =========="
ros2 daemon stop 2>/dev/null || true
sleep 2
ros2 daemon start 2>/dev/null || true
sleep 4

ros2 node list | grep -E "camera|rgbd|apriltag|target_3d|imu" || true
tmux list-windows -t "$SESSION" || true

echo "========== DONE: perception-only V3 RGBD_PAIR stack started =========="
echo "Run health check:"
echo "  bash /home/sunrise/project/scripts/check_v3_rgbd_pair_health.sh"
