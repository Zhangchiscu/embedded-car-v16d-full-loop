# ============================================================
# 文件说明：system_command.py
# ============================================================
# 本文件不是可直接运行的 Python 程序，而是“整车系统完整联调命令清单”。
#
# 使用场景：
# 当需要完整启动小车系统时，按照本文件中的“终端 1、终端 2、终端 3……”顺序，
# 分别在不同终端中复制并执行对应命令。
#
# 本文件覆盖的完整链路：
# USB 相机节点
# → AprilTag 识别节点
# → 状态机 main_state.py
# → 底盘执行节点 chassis_action_node.py
# → 查看 /robot_state 和 /nav_cmd
# → 下发 /task_target
# → 在 WAIT_CONFIRM 后发布 /confirm_btn
#
# 注意：
# 1. 每个“终端”代表需要新开一个终端窗口，不是一次性全部粘贴运行。
# 2. 每个新终端都要先执行 source /opt/tros/humble/setup.bash 和 source ~/tros_ws/install/setup.bash。
# 3. 本文件适合正式整车联调时使用。
# 4. 不要用 python3 system_command.py 运行本文件。
# ============================================================

#终端 1：相机
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 /home/sunrise/project/vision/usb_camera_ros_node.py

#终端 2：AprilTag
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.12 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/image_raw \
  -r /camera_info:=/camera_info

#终端 3：状态机
cd /home/sunrise/project/state_machine
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 main_state.py 2>&1 | tee main_state_test.log
#终端 4：底盘

cd /home/sunrise/project/control/chassis
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 chassis_action_node.py \
  --ros-args \
  -p cmd_topic:=/nav_cmd \
  -p cmd_timeout:=2.5

#终端 5：看监听状态——流程任务
source /opt/tros/humble/setup.bash
ros2 topic echo /robot_state

#终端 6：看底盘状态命令
source /opt/tros/humble/setup.bash
ros2 topic echo /nav_cmd

#终端 7：下发去 2 号牌任务
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"

#终端 8：进入 WAIT_CONFIRM 后确认
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic pub --once /confirm_btn std_msgs/msg/Bool "{data: true}"

#终端 9：查看状态机输出命令
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic echo /nav_cmd

#终端10 检查实时中点的位置（实时输出April的中点和四角坐标）
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash
ros2 topic echo /detections
完整程序：（输出10次April的中点和四角坐标，最后取得平均值）
cd /home/sunrise/project/state_machine
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 tag_span_monitor.py \
  --ros-args \
  -p target_id:=2 \
  -p distance_cm:=40.0 \
  -p image_center_x:=320.0 \
  -p sample_count:=100 \
  -p print_interval:=0.5

     #April种类
     #标定的实际距离（小车前端到April码）
     #视野的中点x坐标
     #采集次数
     #打印终端时间差