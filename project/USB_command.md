# ============================================================
# 文件说明：USB_command.py
# ============================================================
# 本文件不是可直接运行的 Python 程序，而是“USB 相机与 AprilTag 视觉链路测试命令清单”。
#
# 使用场景：
# 当更换 USB 相机、双目相机，或者需要单独验证视觉链路时，
# 按照本文件中的步骤依次执行命令。
#
# 本文件主要验证：
# 1. USB 相机硬件是否能被 RDK X5 正常打开；
# 2. usb_camera_ros_node.py 是否能发布 /image_raw 和 /camera_info；
# 3. AprilTag 节点是否能订阅 /image_raw 和 /camera_info；
# 4. /detections 是否有 AprilTag 检测结果输出；
# 5. tag_visualizer.py 是否能实现左目图像或检测结果可视化。
#
# 注意：
# 1. 本文件只测试视觉部分，不负责启动状态机和底盘。
# 2. 如果 /image_raw 或 /camera_info 不存在，AprilTag 节点通常无法正常检测。
# 3. 每个新终端都需要先 source ROS2/TROS 环境。
# 4. 不要用 python3 USB_command.py 运行本文件。
# ============================================================

#1-调用相机示例
cd /app/pydev_demo/07_usb_camera_sample
python usb_camera_yolov5x.py

#2-启动 USB 相机节点：

source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 ~/project/vision/usb_camera_ros_node.py

    #2-1终端检查话题：

source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic list

   #2-2现在应该看到：

/image_raw
/camera_info
/parameter_events
/rosout

   #2-3再分别检查：
ros2 topic echo /camera_info --once  #如果能看到一大串 k、p、d 参数，说明 /camera_info 已经发布成功。

#3-启动 AprilTag----现在启动 AprilTag 时，要明确 remap
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 run apriltag_ros apriltag_node \
  --ros-args \
  -p family:=36h11 \
  -p size:=0.12 \
  -p detector.decimate:=1.0 \
  -r /image_rect:=/image_raw \
  -r /camera_info:=/camera_info

#4-检测/detections：（前两行代码是找路径，新开的终端必须运行
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

ros2 topic list

#5-查看 AprilTag 检测结果

ros2 topic echo /detections

#左目可视化
source /opt/tros/humble/setup.bash
source ~/tros_ws/install/setup.bash

python3 /home/sunrise/project/vision/tag_visualizer.py




