#!/usr/bin/env bash
set +e

SESSION=camera_only_test
PROJECT=/home/sunrise/project

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

fail() {
  echo "[FAIL] $*"
  exit 1
}

ok() {
  echo "[OK] $*"
}

echo "========== V16D STATE ONLY START =========="
echo "[INFO] This script will NOT start chassis."
echo "[INFO] This script will NOT kill or restart camera/perception."

echo "========== stop chassis first =========="
bash "$PROJECT/scripts/stop_chassis_only_v16d.sh" || true

echo "========== stop old state machine first =========="
pkill -9 -f "main_state_target3d.py" 2>/dev/null || true
tmux kill-window -t "$SESSION:7_state_v16d" 2>/dev/null || true

echo "========== wait visual settle =========="
sleep 4

echo "========== check warm perception after control stopped =========="
WARM_READY_TIMEOUT="${WARM_READY_TIMEOUT:-10}" WARM_STRICT_TARGET="${WARM_STRICT_TARGET:-1}" \
  bash "$PROJECT/scripts/check_v16d_warm_ready.sh" || fail "warm perception not ready"

echo "========== start state machine only =========="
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
pgrep -af "main_state_target3d.py" >/tmp/v16d_state_pgrep.txt \
  || fail "state machine not running"

ok "state machine running"

echo "========== confirm chassis absent =========="
pgrep -af "chassis_action_node|chassis_action_node_SH.py" && fail "chassis process still exists"
ros2 node list | grep -E "^/chassis_action_node$" && fail "/chassis_action_node still visible"

ok "chassis absent"

echo "========== STATE ONLY READY =========="
echo "You can now dry-run task_target=2 without chassis execution."
echo "========== V16D STATE ONLY PASS =========="
