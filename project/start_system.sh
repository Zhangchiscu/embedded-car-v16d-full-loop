#!/bin/bash

# 启动 ROS2 环境
source /opt/ros/humble/setup.bash

echo "========== 启动主状态机 =========="
cd /home/sunrise/project/state_machine
python3 main_state_relaxed.py &
STATE_PID=$!

sleep 1

echo "========== 启动交互反馈节点 =========="
cd /home/sunrise/project/state_machine
python3 interaction_feedback_node.py &
INTERACTION_PID=$!

echo "========== 系统已启动 =========="
echo "状态机 PID: $STATE_PID"
echo "交互节点 PID: $INTERACTION_PID"
echo "按 Ctrl+C 退出全部程序"

# Ctrl+C 时同时关闭两个进程
trap "echo '正在关闭系统...'; kill $STATE_PID $INTERACTION_PID; exit" INT

# 等待后台进程
wait