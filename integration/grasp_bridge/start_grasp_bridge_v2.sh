#!/usr/bin/env bash
set -Eeuo pipefail

PROJECT="${PROJECT:-/home/sunrise/project}"
CHASSIS_DIR="$PROJECT/control/chassis"
SESSION="${TMUX_SESSION:-camera_only_test}"
WINDOW="${GRASP_WINDOW:-8_grasp_bridge}"
LOG_DIR="$PROJECT/logs"
mkdir -p "$LOG_DIR"

TS="$(date +%Y%m%d_%H%M%S)"
LOG="$LOG_DIR/${TS}_waitconfirm_grasp_return_v2.log"

pkill -TERM -f "waitconfirm_grasp_return_node_v2.py" 2>/dev/null || true
sleep 0.5

if tmux has-session -t "$SESSION" 2>/dev/null; then
    tmux kill-window -t "$SESSION:$WINDOW" 2>/dev/null || true
    tmux new-window -d -t "$SESSION" -n "$WINDOW" \
      "bash -lc 'cd \"$CHASSIS_DIR\" && exec python3 waitconfirm_grasp_return_node_v2.py --ros-args -p post_stow_delay_s:=20.0 -p auto_start:=true 2>&1 | tee -a \"$LOG\"'"
else
    nohup bash -lc \
      "cd '$CHASSIS_DIR' && exec python3 waitconfirm_grasp_return_node_v2.py --ros-args -p post_stow_delay_s:=20.0 -p auto_start:=true" \
      >"$LOG" 2>&1 &
fi

for _ in $(seq 1 30); do
    if ros2 node list 2>/dev/null | grep -qx '/waitconfirm_grasp_return_node'; then
        echo "[OK] /waitconfirm_grasp_return_node running"
        echo "Log: $LOG"
        exit 0
    fi
    sleep 0.3
done

echo "[FAIL] grasp bridge node did not appear"
echo "Check: $LOG"
exit 1
