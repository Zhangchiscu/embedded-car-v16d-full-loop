# ============================================================
# 文件说明：system_command_SH_filename_updated.md
# ============================================================
# 本文件不是可直接运行的 Python 程序，而是“整车系统完整联调命令清单”。
#
# 当前适配文件名：
#   状态机：/home/sunrise/project/state_machine/main_state_SH.py
#   底盘节点：/home/sunrise/project/control/chassis/chassis_action_node_SH.py
#   搜索微动作模块：/home/sunrise/project/control/chassis/micro_motion_module_SH.py
#
# 当前流程：
#   IDLE
#   → NAV_TO_TAG：去 ID 2
#   → WAIT_CONFIRM：等待确认
#   → DELIVERY_DONE
#   → SEARCH_HOME：输出 SEARCH_LEFT 搜索 ID 0
#   → RETURN_HOME：看到 ID 0 后正常返航
#   → IDLE
#
# 注意：
# 1. 每个“终端”代表需要新开一个终端窗口，不是一次性全部粘贴运行。
# 2. 每个新终端都要先 source ROS/TROS 环境。
# 3. 不要用 python3 system_command_SH_filename_updated.md 运行本文件。
# 4. 若 chassis_action_node_SH.py 内部仍写着 from micro_motion_module import ...，
#    则需要先把 micro_motion_module_SH.py 同步为 micro_motion_module.py，或修改 import。
# ============================================================


# ============================================================
# 终端 0：完整测试前的语法检查，建议先做
# ============================================================
cd /home/sunrise/project

python3 -m py_compile /home/sunrise/project/state_machine/main_state_SH.py
python3 -m py_compile /home/sunrise/project/control/chassis/chassis_action_node_SH.py
python3 -m py_compile /home/sunrise/project/control/chassis/micro_motion_module_SH.py

# 检查底盘节点实际 import 的微动作模块名称
# 如果看到：from micro_motion_module import ...
# 且你们只保留了 micro_motion_module_SH.py，运行时会找不到模块。
grep -n "micro_motion" /home/sunrise/project/control/chassis/chassis_action_node_SH.py

# 兼容方案 A：不改代码，复制一份同名模块给 import 使用
# cp /home/sunrise/project/control/chassis/micro_motion_module_SH.py \
#    /home/sunrise/project/control/chassis/micro_motion_module.py

# 兼容方案 B：改 chassis_action_node_SH.py 内部 import 为 micro_motion_module_SH
# 例如：from micro_motion_module_SH import micro_left, micro_right, micro_forward, search_left, search_right


# ============================================================
# 终端 1：启动 USB 双目相机左目图像节点
# 功能：
#   /dev/video0
#   → 裁剪左目图像
#   → 发布 /image_raw 和 /camera_info
# ============================================================
cd /home/sunrise/project/vision
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 /home/sunrise/project/vision/usb_camera_ros_node.py


# ============================================================
# 终端 2：启动 AprilTag 检测节点
# 功能：
#   订阅 /image_raw + /camera_info
#   发布 /detections
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.12 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/image_raw \
  -r /camera_info:=/camera_info


# ============================================================
# 终端 3：启动状态机 main_state_SH.py
# 功能：
#   订阅 /detections、/task_target、/confirm_btn
#   发布 /robot_state、/nav_cmd
#
# 关键流程：
#   WAIT_CONFIRM 确认 true
#   → SEARCH_HOME 发布 SEARCH_LEFT 搜索 ID 0
#   → 检测到 ID 0 后进入 RETURN_HOME
# ============================================================
cd /home/sunrise/project/state_machine
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 main_state_SH.py 2>&1 | tee main_state_SH_test.log


# ============================================================
# 终端 4：启动底盘执行节点 chassis_action_node_SH.py
# 功能：
#   订阅 /nav_cmd
#   执行 MICRO_LEFT / MICRO_RIGHT / FORWARD_STEP / SEARCH_LEFT / STOP 等命令
#
# 说明：
#   cmd_timeout=2.5 适配当前“短动作 + 等待重新识别”的状态机节奏。
#   micro_cooldown=0.5 适配 SEARCH_HOME 中每隔约 0.8s 搜索动作一次。
# ============================================================
cd /home/sunrise/project/control/chassis
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 chassis_action_node_SH.py \
  --ros-args \
  -p cmd_topic:=/nav_cmd \
  -p cmd_timeout:=2.5 \
  -p micro_cooldown:=0.5


# ============================================================
# 终端 5：监听状态机状态 /robot_state
# 重点观察：
#   IDLE
#   NAV_TO_TAG
#   WAIT_CONFIRM
#   DELIVERY_DONE
#   SEARCH_HOME
#   RETURN_HOME
#   SAFE_STOP
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /robot_state


# ============================================================
# 终端 6：监听底盘命令 /nav_cmd
# 重点观察：
#   MICRO_LEFT
#   MICRO_RIGHT
#   FORWARD_STEP
#   SEARCH_LEFT
#   STOP
#
# SEARCH_HOME 阶段：
#   如果看不到 ID 0，应该间隔输出 SEARCH_LEFT，而不是 MICRO_LEFT。
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /nav_cmd


# ============================================================
# 终端 7：检查 AprilTag 检测结果 /detections
# 功能：确认当前相机是否能识别 ID 2 或 ID 0。
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /detections


# ============================================================
# 终端 8：下发去 2 号牌任务
# 预期：
#   IDLE → NAV_TO_TAG
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"


# ============================================================
# 终端 9：进入 WAIT_CONFIRM 后模拟确认
# 预期：
#   WAIT_CONFIRM
#   → DELIVERY_DONE
#   → SEARCH_HOME
#   → /nav_cmd 间隔输出 SEARCH_LEFT
#   → 看到 ID 0 后进入 RETURN_HOME
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /confirm_btn std_msgs/msg/Bool "{data: true}"


# ============================================================
# 终端 10：单独测试 SEARCH_LEFT / SEARCH_RIGHT 底盘动作
# 目的：先验证 chassis_action_node_SH.py 能否识别新命令。
# 前提：终端 4 底盘节点已经启动；第一次必须架空小车。
# ============================================================
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /nav_cmd std_msgs/msg/String "{data: 'SEARCH_LEFT'}"
ros2 topic pub --once /nav_cmd std_msgs/msg/String "{data: 'SEARCH_RIGHT'}"


# ============================================================
# 终端 11：单独直接测试 micro_motion_module_SH.py，不经过 ROS
# 目的：确认搜索动作幅度是否合适。
# 前提：第一次必须架空小车。
# ============================================================
cd /home/sunrise/project/control/chassis

python3 micro_motion_module_SH.py search_left
python3 micro_motion_module_SH.py search_right


# ============================================================
# 终端 12：完整 SEARCH_HOME / RETURN_HOME 测试流程
# ============================================================
# 1. 正常下发 ID 2：
#      ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"
#
# 2. 到 WAIT_CONFIRM 后确认：
#      ros2 topic pub --once /confirm_btn std_msgs/msg/Bool "{data: true}"
#
# 3. 确认进入 SEARCH_HOME 后，先不要让相机看到 ID 0：
#      观察 /nav_cmd 是否间隔输出 SEARCH_LEFT。
#
# 4. 把 ID 0 放进相机视野：
#      观察 /robot_state 是否从 SEARCH_HOME 切换到 RETURN_HOME。
#
# 5. 让 ID 0 满足到达条件：
#      观察 /robot_state 是否最终回到 IDLE。
# ============================================================


# ============================================================
# 终端 13：可选，可视化 AprilTag 识别画面
# 注意：
#   可视化窗口可能增加延迟，只建议调试/录屏时开启。
# ============================================================
cd /home/sunrise/project/vision
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 /home/sunrise/project/vision/tag_visualizer.py
