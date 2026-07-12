#!/usr/bin/env bash
set +e

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

ros2 topic pub --once /nav_cmd std_msgs/msg/String "{data: STOP}" 2>/dev/null || true

pkill -9 -f "main_state_target3d.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node_SH.py" 2>/dev/null || true
pkill -9 -f "chassis_action_node" 2>/dev/null || true

tmux list-windows -t camera_only_test -F '#{window_index}:#{window_name}' 2>/dev/null \
  | grep -E "6_chassis|7_state" \
  | cut -d: -f1 \
  | sort -rn \
  | while read -r w; do
      tmux kill-window -t camera_only_test:$w 2>/dev/null || true
    done

echo "Control stopped. Perception is still running."
