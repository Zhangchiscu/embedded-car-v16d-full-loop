#!/usr/bin/env bash
set +e

SESSION=camera_only_test
PROJECT=/home/sunrise/project
VISION_DIR=$PROJECT/vision

TIMEOUT_S="${VISION_READY_TIMEOUT:-20}"
STRICT_TARGET="${FAST20_STRICT_TARGET:-0}"
KEEP_WARM="${KEEP_WARM:-0}"

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

now_s() {
  date +%s
}

elapsed_s() {
  echo $(($(now_s) - T0))
}

log() {
  echo "[$(elapsed_s)s] $*"
}

topic_once() {
  local topic="$1"
  timeout 1 ros2 topic echo "$topic" --once >/tmp/fast20_topic_once.txt 2>/dev/null
}

wait_topic() {
  local topic="$1"
  local label="$2"
  local deadline="$3"

  log "wait $label: $topic"

  while true; do
    if topic_once "$topic"; then
      log "OK $label"
      return 0
    fi

    if [ "$(elapsed_s)" -ge "$deadline" ]; then
      log "FAIL $label timeout"
      return 1
    fi

    sleep 0.5
  done
}

wait_rgbd_pair_ok() {
  local deadline="$1"

  log "wait rgbd_pair ok"

  while true; do
    timeout 1 ros2 topic echo /camera/rgbd_pair/status --once --full-length > /tmp/fast20_rgbd_status.txt 2>/dev/null

    if grep -q '"ok": true' /tmp/fast20_rgbd_status.txt && grep -q '"reason": "paired"' /tmp/fast20_rgbd_status.txt; then
      log "OK rgbd_pair paired"
      cat /tmp/fast20_rgbd_status.txt
      return 0
    fi

    if [ "$(elapsed_s)" -ge "$deadline" ]; then
      log "FAIL rgbd_pair timeout"
      cat /tmp/fast20_rgbd_status.txt 2>/dev/null || true
      return 1
    fi

    sleep 0.5
  done
}

wait_detection_nonempty() {
  local deadline="$1"

  log "wait AprilTag nonempty detection"

  while true; do
    timeout 1.5 ros2 topic echo /detections --once --full-length > /tmp/fast20_detection.txt 2>/dev/null

    if grep -q "id:" /tmp/fast20_detection.txt; then
      log "OK AprilTag detection"
      cat /tmp/fast20_detection.txt
      return 0
    fi

    if [ "$(elapsed_s)" -ge "$deadline" ]; then
      log "FAIL AprilTag detection timeout"
      cat /tmp/fast20_detection.txt 2>/dev/null || true
      return 1
    fi

    sleep 0.5
  done
}

wait_target3d_usable() {
  local deadline="$1"

  log "publish target id=2"
  timeout 2 ros2 topic pub --once /target_3d_target_id std_msgs/msg/Int32 "{data: 2}" >/tmp/fast20_set_id2.txt 2>&1 || true

  log "wait target_3d usable"

  while true; do
    timeout 1.5 ros2 topic echo /target_3d --once --full-length > /tmp/fast20_target3d.txt 2>/dev/null

    if grep -q '"control_usable": true' /tmp/fast20_target3d.txt; then
      log "OK target_3d usable"
      cat /tmp/fast20_target3d.txt
      return 0
    fi

    if [ "$(elapsed_s)" -ge "$deadline" ]; then
      log "FAIL target_3d usable timeout"
      cat /tmp/fast20_target3d.txt 2>/dev/null || true
      return 1
    fi

    sleep 0.5
  done
}

T0=$(now_s)

echo "========== START V16D PARALLEL FAST20 =========="
log "TIMEOUT_S=$TIMEOUT_S STRICT_TARGET=$STRICT_TARGET KEEP_WARM=$KEEP_WARM"

# 如果视觉已经热启动，不要杀相机。比赛时推荐用 KEEP_WARM=1。
if [ "$KEEP_WARM" = "1" ]; then
  if topic_once /camera/color/image_raw && topic_once /camera/depth/image_raw; then
    log "warm camera already alive, skip killing perception"
    wait_rgbd_pair_ok "$TIMEOUT_S" || exit 1
    if [ "$STRICT_TARGET" = "1" ]; then
      wait_detection_nonempty "$TIMEOUT_S" || exit 1
      wait_target3d_usable "$TIMEOUT_S" || exit 1
    fi
    log "READY warm perception"
    exit 0
  fi
fi

log "stop old perception nodes"
tmux kill-session -t "$SESSION" 2>/dev/null || true

pkill -9 -f "gemini_330_series.launch.py" 2>/dev/null || true
pkill -9 -f "orbbec_camera" 2>/dev/null || true
pkill -9 -f "component_container.*camera" 2>/dev/null || true
pkill -9 -f "rgbd_pair_gate" 2>/dev/null || true
pkill -9 -f "apriltag_node" 2>/dev/null || true
pkill -9 -f "apriltag_ros" 2>/dev/null || true
pkill -9 -f "target_3d_monitor.py" 2>/dev/null || true
pkill -9 -f "imu_stationary_node.py" 2>/dev/null || true

sleep 1

log "start camera"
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

sleep 0.3

log "start rgbd_pair_gate immediately"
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

sleep 0.3

log "start apriltag immediately"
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

sleep 0.3

log "start target_3d immediately"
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

# 关键优化：不再 ros2 daemon stop/start。
# 原脚本这里会 stop daemon、kill daemon、sleep、start daemon，再 sleep，这会额外拖慢且影响图发现。

wait_topic /camera/color/image_raw RAW_COLOR "$TIMEOUT_S" || exit 1
wait_topic /camera/depth/image_raw RAW_DEPTH "$TIMEOUT_S" || exit 1
wait_rgbd_pair_ok "$TIMEOUT_S" || exit 1

if [ "$STRICT_TARGET" = "1" ]; then
  wait_detection_nonempty "$TIMEOUT_S" || exit 1
  wait_target3d_usable "$TIMEOUT_S" || exit 1
fi

log "========== DONE V16D PARALLEL FAST20 =========="
tmux list-windows -t "$SESSION" || true
