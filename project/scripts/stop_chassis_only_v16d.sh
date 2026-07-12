#!/usr/bin/env bash
set +e

SESSION=camera_only_test

echo "========== STOP CHASSIS ONLY =========="

pkill -9 -f "chassis_action_node_SH.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node" 2>/dev/null || true

tmux kill-window -t "$SESSION:6_chassis" 2>/dev/null || true
tmux kill-window -t "$SESSION:6_chassis-" 2>/dev/null || true

sleep 1

echo "========== process check =========="
pgrep -af "chassis_action_node|chassis_action_node_SH.py" || echo "[OK] no chassis process"

echo "========== ros node check =========="
ros2 node list | grep -E "^/chassis_action_node$" && echo "[WARN] /chassis_action_node still visible in ROS graph" || echo "[OK] /chassis_action_node not visible"

echo "========== DONE =========="
