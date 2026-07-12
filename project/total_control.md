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
ros2 topic pub /nav_cmd std_msgs/msg/String "{data: 'MICRO_LEFT'}" -r 1

#终端11——按钮和蜂鸣器与状态机和交互节点的关系
方案1（每个模块分别开终端控制）：
交互节点的路径：home/sunrise/project/state_machine（interaction_feedback——node.py）
找到路径后，在该终端下找到ROS2的的python库rclpy(main_state_relaxed和interaction_feedback都是ROS2节点代码)：source /opt/ros/humble/setup.bash
然后运行python3 interaction_feedback_node.py,终端会反馈：InteractionFeedbackNode started；Waiting for /robot_state ...，说明此时接收状态机的订阅
方案2：用start_system.sh同时触发state_machine_relaxed和interaction_feedback模块，
文件路径：home/sunrise/project/
终端指令：cd ~/project
./start_system.sh