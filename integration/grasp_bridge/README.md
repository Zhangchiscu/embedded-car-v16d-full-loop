# V16D 导航—抓取—20秒等待—返航 ROS V2

## 设计结论

- 不再停止/重启 `chassis_action_node_SH.py`。
- `chassis_action_node_SH.py` 是唯一底盘 GPIO 控制者。
- OpenMV 抓取节点通过两个 ROS service 调整 v：
  - `/grasp_v_forward_step`
  - `/grasp_v_backward_step`
- 两个 service 默认只允许在 `robot_state=WAIT_CONFIRM` 时执行。
- `WAIT_CONFIRM` 自动超时被关闭；抓取失败时永久停车等待人工处理。
- OpenMV 输出 `RESULT OK` 时，现有主线已经完成
  `STEP_DIRECT_STOW_AFTER_PICK_WITH_OBJECT` 并执行 `stop_arm`。
- 从 `RESULT OK` 起等待 20 秒，随后自动发布 `/delivery_done=true`。
- 状态机随后切换 ID0 并执行原返航逻辑。

## 部署

将整个目录放到开发板，例如 `/home/sunrise/V16D_NAV_GRASP_ROS_V2`，执行：

```bash
cd /home/sunrise/V16D_NAV_GRASP_ROS_V2
bash install_nav_grasp_ros_v2.sh
```

安装会自动备份原始底盘节点和状态机。

## 启动顺序

重启原 V16D 视觉与控制链路后，启动抓取桥：

```bash
cd /home/sunrise/V16D_NAV_GRASP_ROS_V2
bash start_grasp_bridge_v2.sh
```

检查：

```bash
ros2 service list | grep grasp_v
ros2 node list | grep waitconfirm_grasp_return_node
ros2 topic echo /grasp_bridge_status
```

预期服务：

```text
/grasp_v_forward_step
/grasp_v_backward_step
```

## 完整流程

```text
ID2导航
→ WAIT_CONFIRM
→ 抓取桥自动启动
→ OpenMV观察
→ ROS服务调v
→ OpenMV调u并抓取
→ 机械臂后仰收纳
→ RESULT OK
→ 保持STOP等待20秒
→ 自动发布/delivery_done
→ ID0返航
→ IDLE
```

## 失败行为

任何以下情况都不会发布 `/delivery_done`：

- OpenMV 无目标；
- v 调整失败；
- 抓取 `FAIL_SCAN/FAIL_ALIGN/FAIL_V_UNCALIBRATED`；
- 底盘 service 被拒绝；
- 20秒期间状态不再是 `WAIT_CONFIRM`。

此时小车保持 `WAIT_CONFIRM` 和 `STOP`，等待人工处理。
