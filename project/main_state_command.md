# ============================================================
# 文件说明：main_state_command.md
# ============================================================
# 本文件不是可直接运行的 Python 程序，而是“状态机与底盘控制链路测试命令清单”。
#
# 使用场景：
# 当视觉节点已经确认正常，或者只想单独测试状态机、/robot_state、
# /nav_cmd、/task_target、/confirm_btn 和底盘动作节点时，可以参考本文件。
#
# 本文件主要验证：
# 1. main_state.py 是否能正常启动；
# 2. 状态机是否持续发布 /robot_state；
# 3. 状态机是否根据任务和识别结果发布 /nav_cmd；
# 4. /task_target 是否能下发目标站点编号；
# 5. /confirm_btn 是否能模拟确认按钮；
# 6. chassis_action_node.py 是否能订阅 /nav_cmd 并驱动底盘动作。
#
# 注意：
# 1. 本文件不负责启动 USB 相机和 AprilTag 检测节点。
# 2. 如果没有 /detections 输入，状态机可能会停留在等待目标牌的状态。
# 3. 真实跑车时，建议先启动状态机和底盘节点，再下发 /task_target。
# 4. 每个新终端都需要先 source ROS2/TROS 环境。
# 5. 不要用 python3 main_state_command.py 运行本文件。
# ============================================================

#1-启动状态机
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 /home/sunrise/project/state_machine/main_state.py

#2-查看状态机状态-新开一个终端：

source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /robot_state

#3-查看底盘控制命令
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /nav_cmd

#4-下发任务：去 2 号目标牌
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"

#等待确认：模拟按键确认
# source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /confirm_btn std_msgs/msg/Bool "{data: true}"

#启动底盘动作节点
cd /home/sunrise/project/control/chassis

source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 chassis_action_node.py \
--ros-args \
-p cmd_topic:=/nav_cmd \
-p normal_speed:=35 \
-p slow_speed:=20 \
-p cmd_timeout:=0.5 \
-p brake_time:=0.03
