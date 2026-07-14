# Embedded Car V16D Full Loop

[中文说明](README_CN.md) ｜ [完整闭环启动指令](docs/README_完整闭环启动说明.md)


## Verified baseline

Verified on 2026-07-12:

1. Navigate from ID0 toward AprilTag ID2.
2. Enter WAIT_CONFIRM.
3. OpenMV detects the blue object.
4. RDK calls ROS chassis services to adjust OpenMV v.
5. The arm adjusts u and performs grasping.
6. The arm returns to the carry-stow pose.
7. A human confirms that the object is physically held.
8. `/delivery_done` is published.
9. The robot returns to AprilTag ID0.

## Safety decision

The current baseline does not treat the OpenMV action result alone as proof
that the object is physically held. Return is triggered only after human
confirmation.

## Important runtime files

- `project/state_machine/main_state_target3d.py`
- `project/control/chassis/chassis_action_node_SH.py`
- `project/control/chassis/micro_motion_module_SH.py`
- `project/control/chassis/chassis_common.py`
- `project/control/chassis/waitconfirm_grasp_return_node_v2.py`
- `openmv/car_observe_only_from_main.py`
- `openmv/calib_uv_only.py`
- `openmv/car_blue_grasp_full_vcomp_once.py`

## Repository purpose

This repository is a source-code baseline. Runtime logs, rosbag files,
compiled files, credentials and full system backup archives are deliberately
excluded.
