#!/usr/bin/env bash
# Auto-start wrapper for the target3d closed-loop tmux stack.
# This script is intended to be called by systemd at boot.

set -e

SESSION="target3d_test"
SCRIPT_DIR="/home/sunrise/project/scripts"

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source /home/sunrise/tros_ws/install/setup.bash 2>/dev/null || true

sleep 8

cd "${SCRIPT_DIR}"

tmux kill-session -t "${SESSION}" 2>/dev/null || true

AUTO_ATTACH=0 bash start_target3d_closed_loop_tmux.sh

while tmux has-session -t "${SESSION}" 2>/dev/null; do
    sleep 5
done
