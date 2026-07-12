# V16D 成功配置记录

## 成功现象
小车能够在 AprilTag ID2 引导下正常前进。

## 成功链路
Gemini 336 → rgbd_pair → AprilTag → target_3d → main_state_target3d → /nav_cmd → chassis_action_node_SH

## 感知启动脚本
scripts/start_v16d_rgbd_pair_fixedres_noimu.sh

## 关键配置
- color: 1280x720 @ 15fps
- depth: 848x480 @ 15fps
- IMU: disabled
- target_3d imu_gate_enable=false
- control_stable_frames=3
- span-depth crosscheck 不再作为硬门控
- 状态机启动后必须发布 /task_target=2

## 启动顺序
1. 检查 Orbbec USB:
   lsusb | grep -Ei "2bc5|orbbec|gemini"

2. 启动感知:
   bash /home/sunrise/project/scripts/start_v16d_rgbd_pair_fixedres_noimu.sh

3. 确认 target_3d:
   ros2 topic pub --once /target_3d_target_id std_msgs/msg/Int32 "{data: 2}"
   timeout 10 ros2 topic echo /target_3d --full-length --once

4. 启动底盘:
   cd /home/sunrise/project/control/chassis
   python3 chassis_action_node_SH.py

5. 启动状态机:
   cd /home/sunrise/project/state_machine
   python3 main_state_target3d.py

6. 只发一次任务:
   ros2 topic pub --once /task_target std_msgs/msg/Int32 "{data: 2}"

## 注意事项
- 不要低电量测试。
- 不要反复 burst 发布 /task_target=2。
- 不要重新启用 IMU gate。
- 不要随意改相机分辨率。
- 不要用 node list 判断视觉是否正常，必须看 raw/color/depth 和 target_3d stable。
