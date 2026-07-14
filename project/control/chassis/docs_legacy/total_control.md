#终端1-跑相机
source /opt/tros/humble/setup.bash
ros2 launch mipi_cam mipi_cam_640x480_bgr8.launch.py
#终端2-跑 AprilTag 检测
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash
ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.12 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/image_raw \
  -r /camera_info:=/image_raw/camera_info
#终端3-看原始检测结果
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash
ros2 topic echo /detections
#终端4-执行控制
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash
python3 ~/project/state_machine/main_state_relaxed.py
#终端5-看状态
source /opt/tros/humble/setup.bash
ros2 topic echo /robot_state
#终端6-看控制命令
source /opt/tros/humble/setup.bash
ros2 topic echo /nav_cmd
#终端7-手动给任务目标，比如你要去找 2 号牌，开新终端执行
source /opt/tros/humble/setup.bash
ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"
#终端8-怎么模拟确认按钮，当状态已经进入 WAIT_CONFIRM 后，再开新终端执行：
source /opt/tros/humble/setup.bash
ros2 topic pub --once /confirm_btn std_msgs/msg/Bool "{data: true}"
#终端9底盘节点
cd ~/project/control/chassis

source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 chassis_action_node.py \
  --ros-args \
  -p cmd_topic:=/nav_cmd \
  -p normal_speed:=35 \
  -p slow_speed:=20 \
  -p cmd_timeout:=0.5 \
  -p brake_time:=0.03
#终端10-测试终端，测试随时可转可停止：
ros2 topic pub /nav_cmd std_msgs/msg/String "{data: 'LEFT'}" -r 10