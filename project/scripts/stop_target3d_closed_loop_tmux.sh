#!/usr/bin/env bash
# stop_target3d_closed_loop_tmux.sh
#
# 功能：
#   停止 start_target3d_closed_loop_tmux.sh 创建的 tmux 会话。

SESSION="target3d_test"

if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "[INFO] Killing tmux session: ${SESSION}"
    tmux kill-session -t "${SESSION}"
else
    echo "[INFO] No tmux session named ${SESSION}"
fi
