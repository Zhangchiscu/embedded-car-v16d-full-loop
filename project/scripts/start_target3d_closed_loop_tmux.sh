#!/usr/bin/env bash
# -*- coding: utf-8 -*-
#
# start_target3d_closed_loop_tmux.sh
#
# 功能：
#   一键启动 Gemini 336 / AprilTag / target_3d / main_state_target3d / chassis_action_node_SH
#   闭环测试链路，避免手动开多个终端。
#
# 基本思路：
#   使用 tmux 创建一个名为 target3d_test 的会话；
#   每个核心节点放在一个独立 tmux window；
#   这样即使通过 SSH 连接开发板，也可以在一个终端里管理全部进程。
#
# 注意：
#   1. 本脚本只负责启动测试链路，不会自动发布 /task_target=2；
#   2. 发布任务、确认按钮、急停仍然建议人工操作；
#   3. 实车落地测试前必须确认底盘方向和急停命令可用；
#   4. 不要同时运行旧的 start_system.sh，避免两个状态机或两个底盘节点抢 /nav_cmd。
#
# 常用操作：
#   默认观察启动：bash start_target3d_closed_loop_tmux.sh
#   显式启用控制：bash start_target3d_closed_loop_tmux.sh --control
#   进入：tmux attach -t target3d_test
#   切换窗口：Ctrl+b，然后按窗口编号；或 Ctrl+b，然后按 n/p
#   停止全部：tmux kill-session -t target3d_test

set -e

SESSION="target3d_test"
ENABLE_CONTROL="${ENABLE_CONTROL:-0}"

# Explicit CLI switch, avoids environment-variable passing ambiguity.
# Usage:
#   bash start_target3d_closed_loop_tmux.sh --control
#   bash start_target3d_closed_loop_tmux.sh --observe
case "${1:-}" in
    --control)
        ENABLE_CONTROL="1"
        ;;
    --observe)
        ENABLE_CONTROL="0"
        ;;
esac

echo "[DEBUG] ENABLE_CONTROL=${ENABLE_CONTROL}, AUTO_ATTACH=${AUTO_ATTACH:-1}"

PROJECT_DIR="/home/sunrise/project"
VISION_DIR="${PROJECT_DIR}/vision"
STATE_DIR="${PROJECT_DIR}/state_machine"
CHASSIS_DIR="${PROJECT_DIR}/control/chassis"

if ! command -v tmux >/dev/null 2>&1; then
    echo "[ERROR] tmux 未安装。请先执行："
    echo "  sudo apt update"
    echo "  sudo apt install -y tmux"
    exit 1
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "[WARN] tmux session '${SESSION}' 已存在。"
    echo "如需重启，请先执行："
    echo "  tmux kill-session -t ${SESSION}"
    exit 1
fi

echo "[INFO] 创建 tmux session: ${SESSION}"

ROS_SETUP='source /opt/ros/humble/setup.bash; source /opt/tros/humble/setup.bash 2>/dev/null || true; source ~/tros_ws/install/setup.bash 2>/dev/null || true'

# 1. 相机
tmux new-session -d -s "${SESSION}" -n "1_camera" \
    "bash -lc '${ROS_SETUP}; \
    echo [1_camera] Start Gemini 336 camera; \
    ros2 launch orbbec_camera gemini_330_series.launch.py \
        enable_gyro:=true \
        enable_accel:=true \
        enable_sync_output_accel_gyro:=true \
      depth_registration:=true \
      align_target_stream:=COLOR \
      enable_point_cloud:=false \
      enable_colored_point_cloud:=false; \
    exec bash'"

sleep 3

# 2. camera_info_sync
tmux new-window -t "${SESSION}" -n "2_info_sync" \
    "bash -lc 'cd ${VISION_DIR}; ${ROS_SETUP}; \
    echo [2_info_sync] Start sync_image_and_camera_info.py; \
    python3 sync_image_and_camera_info.py; \
    exec bash'"

sleep 1

# 3. AprilTag
tmux new-window -t "${SESSION}" -n "3_apriltag" \
    "bash -lc '${ROS_SETUP}; \
    echo [3_apriltag] Start apriltag_ros node; \
    ros2 run apriltag_ros apriltag_node \
      --ros-args \
      -p family:=36h11 \
      -p size:=0.108 \
      -p detector.decimate:=1.0 \
      -r /image_rect:=/camera/color_sync/image_raw \
      -r /camera_info:=/camera/color_sync/camera_info \
      -r image_rect:=/camera/color_sync/image_raw \
      -r camera_info:=/camera/color_sync/camera_info; \
    exec bash'"

sleep 1

# 4a. IMU stationarity gate
tmux new-window -t "${SESSION}" -n "4_imu_gate" \
    "bash -lc 'cd ${VISION_DIR}; ${ROS_SETUP}; \
    echo [4_imu_gate] Start imu_stationary_node.py; \
    python3 imu_stationary_node.py; \
    exec bash'"

sleep 1

# 4b. target_3d_monitor
tmux new-window -t "${SESSION}" -n "4_target3d" \
    "bash -lc 'cd ${VISION_DIR}; ${ROS_SETUP}; \
    echo [4_target3d] Start target_3d_monitor.py; \
    python3 target_3d_monitor.py; \
    exec bash'"

sleep 1

if [[ "${ENABLE_CONTROL}" == "1" ]]; then
    # 5. 状态机
    tmux new-window -t "${SESSION}" -n "5_state" \
        "bash -lc 'cd ${STATE_DIR}; ${ROS_SETUP}; \
        echo [5_state] Start main_state_target3d.py; \
        python3 main_state_target3d.py; \
        exec bash'"

    sleep 1

    # 6. 底盘节点
    tmux new-window -t "${SESSION}" -n "6_chassis" \
        "bash -lc 'cd ${CHASSIS_DIR}; ${ROS_SETUP}; \
        echo [6_chassis] Start chassis_action_node_SH.py; \
        python3 chassis_action_node_SH.py \
          --ros-args \
          -p cmd_topic:=/nav_cmd \
          -p cmd_timeout:=0.5 \
          -p micro_cooldown:=0.5; \
        exec bash'"
else
    tmux new-window -t "${SESSION}" -n "5_state" \
        "bash -lc 'echo [5_state] DISABLED: set ENABLE_CONTROL=1 after direction test; exec bash'"
    tmux new-window -t "${SESSION}" -n "6_chassis" \
        "bash -lc 'echo [6_chassis] DISABLED: observation-only startup; exec bash'"
fi

sleep 1

# 7. 监控窗口：/nav_cmd + /robot_state + /target_3d
tmux new-window -t "${SESSION}" -n "7_monitor" \
    "bash -lc '${ROS_SETUP}; \
    echo [7_monitor] Monitoring /nav_cmd; \
    ros2 topic echo /nav_cmd; \
    exec bash'"

tmux split-window -h -t "${SESSION}:7_monitor" \
    "bash -lc '${ROS_SETUP}; \
    echo [7_monitor] Monitoring /robot_state; \
    ros2 topic echo /robot_state; \
    exec bash'"

tmux split-window -v -t "${SESSION}:7_monitor.1" \
    "bash -lc '${ROS_SETUP}; \
    echo [7_monitor] Repeated /target_3d snapshot every 2s; \
    while true; do \
      echo ===== target_3d snapshot \$(date +%H:%M:%S) =====; \
      timeout 2 ros2 topic echo --full-length /target_3d --once || true; \
      sleep 2; \
    done; \
    exec bash'"

tmux split-window -v -t "${SESSION}:7_monitor.0" \
    "bash -lc '${ROS_SETUP}; \
    echo [7_monitor] Monitoring /camera_stationary; \
    ros2 topic echo /camera_stationary; \
    exec bash'"

tmux select-layout -t "${SESSION}:7_monitor" tiled

# 8. 手动命令窗口
tmux new-window -t "${SESSION}" -n "8_manual" \
    "bash -lc '${ROS_SETUP}; \
    clear; \
    echo \"[8_manual] 常用手动命令：\"; \
    echo \"\"; \
    echo \"发布 ID2 任务：\"; \
    echo \"  ros2 topic pub /task_target std_msgs/msg/Int32 \\\"{data: 2}\\\" --once\"; \
    echo \"\"; \
    echo \"终端确认投递完成/开始返航：\"; \
    echo \"  ros2 topic pub /delivery_done std_msgs/msg/Bool \\\"{data: true}\\\" --once\"; \
    echo \"\"; \
    echo \"兼容原确认按钮：\"; \
    echo \"  ros2 topic pub /confirm_btn std_msgs/msg/Bool \\\"{data: true}\\\" --once\"; \
    echo \"\"; \
    echo \"急停：\"; \
    echo \"  ros2 topic pub /nav_cmd std_msgs/msg/String \\\"{data: STOP}\\\" --once\"; \
    echo \"\"; \
    echo \"调试切 ID2 / ID0：\"; \
    echo \"  ros2 topic pub /target_3d_target_id std_msgs/msg/Int32 \\\"{data: 2}\\\" --once\"; \
    echo \"  ros2 topic pub /target_3d_target_id std_msgs/msg/Int32 \\\"{data: 0}\\\" --once\"; \
    echo \"\"; \
    echo \"检查 delivery_done 订阅：\"; \
    echo \"  ros2 topic info /delivery_done -v\"; \
    echo \"\"; \
    echo \"检查 IMU gate：\"; \
    echo \"  ros2 topic echo /camera_stationary --once\"; \
    echo \"  ros2 topic echo /target_3d --full-length --once\"; \
    exec bash'"


tmux select-window -t "${SESSION}:7_monitor"

echo "[INFO] 启动完成。进入 tmux："
echo "  tmux attach -t ${SESSION}"
echo ""
echo "[INFO] 重要：本脚本不会自动发布 /task_target=2。"
echo "进入 8_manual 窗口后，根据测试阶段手动发布任务。"
echo ""
echo "[INFO] 停止全部节点："
echo "  tmux kill-session -t ${SESSION}"

if [ "${AUTO_ATTACH:-1}" = "1" ]; then
    tmux attach -t "${SESSION}"
else
    echo "[INFO] AUTO_ATTACH=0，已在后台启动 tmux session，不自动 attach。"
fi
