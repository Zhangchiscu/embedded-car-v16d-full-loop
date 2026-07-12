#!/usr/bin/env bash
set +e

PROJECT=/home/sunrise/project
SESSION=camera_only_test
PERCEPTION="${V16D_PERCEPTION:-$PROJECT/scripts/start_v16d_rgbd_pair_fixedres_noimu_fast.sh}"

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

fail() {
  echo "[FAIL] $*"
  echo "[HINT] Logs: /tmp/v16d_*.txt"
  exit 1
}

ok() {
  echo "[OK] $*"
}

echo "========== V16D READY START =========="

echo "========== check Orbbec USB =========="
lsusb | grep -Ei "2bc5|orbbec|gemini" || fail "NO_ORBBEC_USB. Cold reboot or replug Gemini 336 first."
ok "Orbbec USB detected"

echo "========== check perception script =========="
bash -n "$PERCEPTION" || fail "V16D perception script syntax error"
ok "V16D perception script syntax ok"

echo "========== stop old control nodes =========="
pkill -9 -f "main_state_target3d.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node_SH.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node" 2>/dev/null || true

tmux list-windows -t "$SESSION" -F '#{window_index}:#{window_name}' 2>/dev/null \
  | grep -E "6_chassis|7_state" \
  | cut -d: -f1 \
  | sort -rn \
  | while read -r w; do
      tmux kill-window -t "$SESSION:$w" 2>/dev/null || true
    done

echo "========== start V16D perception =========="
bash "$PERCEPTION"

sleep 3

echo "========== check raw color =========="
timeout 5 ros2 topic echo /camera/color/image_raw --once --field header > /tmp/v16d_color.txt \
  || fail "NO_COLOR. Camera raw color not alive."
ok "raw color alive"

echo "========== check raw depth =========="
timeout 5 ros2 topic echo /camera/depth/image_raw --once --field header > /tmp/v16d_depth.txt \
  || fail "NO_DEPTH. Camera raw depth not alive."
ok "raw depth alive"

echo "========== check rgbd_pair =========="
timeout 5 ros2 topic echo /camera/rgbd_pair/status --once --full-length > /tmp/v16d_rgbd_status.txt \
  || fail "NO_RGBD_STATUS. rgbd_pair not alive."

grep -q '"ok": true' /tmp/v16d_rgbd_status.txt \
  || { cat /tmp/v16d_rgbd_status.txt; fail "rgbd_pair not ok"; }

grep -q '"reason": "paired"' /tmp/v16d_rgbd_status.txt \
  || { cat /tmp/v16d_rgbd_status.txt; fail "rgbd_pair not paired"; }

ok "rgbd_pair paired"

STRICT_TARGET_CHECK="${STRICT_TARGET_CHECK:-0}"

if [ "$STRICT_TARGET_CHECK" = "1" ]; then
  echo "========== check AprilTag ID2 =========="
  timeout 15 bash -lc "ros2 topic echo /detections --full-length | grep -m 3 'id: 2'" > /tmp/v16d_det_id2.txt \
    || fail "NO_STABLE_ID2_2D. Put ID2 in camera view, within 4.2m."

  ok "AprilTag ID2 detected"

  echo "========== check target_3d ID2 stable =========="
  timeout 5 ros2 topic pub --once /target_3d_target_id std_msgs/msg/Int32 "{data: 2}" > /tmp/v16d_set_id2.txt 2>&1 || true
  sleep 2

  timeout 10 ros2 topic echo /target_3d --full-length --once > /tmp/v16d_target3d.txt \
    || fail "NO_TARGET3D. target_3d not publishing."

  grep -q '"control_usable": true' /tmp/v16d_target3d.txt \
    || { cat /tmp/v16d_target3d.txt; fail "target_3d not control_usable"; }

  grep -q '"control_reason": "stable"' /tmp/v16d_target3d.txt \
    || { cat /tmp/v16d_target3d.txt; fail "target_3d not stable"; }

  if grep -q '"distance_stage_by_z": "OUT_OF_RANGE"' /tmp/v16d_target3d.txt; then
    cat /tmp/v16d_target3d.txt
    fail "ID2 is OUT_OF_RANGE. Move car/tag closer than 4.2m."
  fi

  ok "target_3d ID2 stable"
else
  echo "[WARN] STRICT_TARGET_CHECK=0, skip ID2 and target_3d stable check"
fi

echo "========== start chassis =========="
tmux new-window -t "$SESSION" -n 6_chassis \
"bash -lc '
cd /home/sunrise/project/control/chassis
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [6_chassis] Start chassis_action_node_SH.py
PYTHONUNBUFFERED=1 python3 chassis_action_node_SH.py

exec bash
'"

sleep 2
pgrep -af "chassis_action_node_SH.py" > /tmp/v16d_chassis_pgrep.txt \
  || { tmux capture-pane -t "$SESSION:6_chassis" -p -S -160 > /tmp/v16d_chassis_log.txt 2>/dev/null || true; fail "chassis node not running"; }

ok "chassis node running"

echo "========== start state machine =========="
tmux new-window -t "$SESSION" -n 7_state_v16d \
"bash -lc '
cd /home/sunrise/project/state_machine
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo [7_state_v16d] Start main_state_target3d.py
PYTHONUNBUFFERED=1 python3 main_state_target3d.py

exec bash
'"

sleep 3
pgrep -af "main_state_target3d.py" > /tmp/v16d_state_pgrep.txt \
  || { tmux capture-pane -t "$SESSION:7_state_v16d" -p -S -200 > /tmp/v16d_state_log.txt 2>/dev/null || true; fail "state machine not running"; }

ok "state machine running"

echo "========== READY =========="
echo "V16D perception + chassis + state are running."
echo "Robot is waiting for /task_target=2."
echo "It should NOT move before task is sent."
echo ""
echo "Start task:"
echo "  bash /home/sunrise/project/scripts/send_task2_once.sh"
echo ""
echo "Stop control:"
echo "  bash /home/sunrise/project/scripts/stop_control_v16d.sh"
echo "========== V16D READY PASS =========="
