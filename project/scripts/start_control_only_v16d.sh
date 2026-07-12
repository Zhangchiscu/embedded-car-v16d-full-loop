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

echo "========== V16D CONTROL ONLY START =========="
echo "[INFO] This script will NOT kill or restart camera/perception."

echo "========== check warm perception first =========="
WARM_READY_TIMEOUT="${WARM_READY_TIMEOUT:-8}" WARM_STRICT_TARGET="${WARM_STRICT_TARGET:-0}" \
  bash "$PROJECT/scripts/check_v16d_warm_ready.sh" || fail "warm perception not ready"

echo "========== vision mode =========="
if [ -f /tmp/v16d_vision_mode.txt ]; then
  echo "Vision mode: $(cat /tmp/v16d_vision_mode.txt)"
else
  echo "Vision mode: UNKNOWN"
fi

echo "========== stop old control nodes only =========="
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
pgrep -af "chassis_action_node_SH.py" >/tmp/v16d_chassis_pgrep.txt \
  || fail "chassis node not running"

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
pgrep -af "main_state_target3d.py" >/tmp/v16d_state_pgrep.txt \
  || fail "state machine not running"

ok "state machine running"

echo "========== CONTROL READY =========="
echo "Vision is warm. Chassis + state machine are running."
echo "Robot should wait for /task_target=2."
echo ""
echo "Start task:"
echo "  bash /home/sunrise/project/scripts/send_task2_ack.sh"
echo "========== V16D CONTROL ONLY PASS =========="
