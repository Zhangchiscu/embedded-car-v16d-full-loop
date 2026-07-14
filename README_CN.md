# 嵌入式小车 V16D：搜索—导航—抓取—返航—自动放置完整闭环

[English README](README.md) ｜ [完整启动指令](docs/README_完整闭环启动说明.md)

## 1. 项目概述

本仓库保存嵌入式小车 V16D 的实车成功基线。当前已完成并验证以下完整任务链：

```text
初始视野内无 AprilTag ID2
→ 小车原地旋转搜索
→ 重新发现 ID2
→ 恢复视觉导航
→ 到达 ID2 并进入 WAIT_CONFIRM
→ OpenMV 识别蓝色物块
→ ROS 服务控制底盘前后微调 v
→ OpenMV / 机械臂调整 u 并执行抓取
→ 机械臂带物后仰收纳
→ 等待 20 秒
→ 自动发布 /delivery_done
→ 小车切换 ID0 并返航
→ robot_state 回到 IDLE
→ 自动放置节点触发
→ 机械臂放下物块
→ 机械臂回到空载收纳姿态
```

当前成功版本保存于：

```text
分支：
baseline/search-nav-grasp-return-place-20260714

提交：
5dbf8cd

标签：
v16d-search-nav-grasp-return-place-pass-20260714
```

## 2. 已验证功能

### 2.1 AprilTag 视觉导航

- Gemini 336 RGB-D 图像采集；
- RGB-D 时间同步；
- AprilTag ID2 去程导航；
- AprilTag ID0 返航；
- FAR_2D 与 target_3d 控制逻辑已保留；
- 远距离进入 3D 工作区后切换至三维闭环。

### 2.2 目标丢失重捕获

已完成实车验证：

```text
任务开始时看不到 ID2
→ WAIT_TARGET_VISIBLE / REACQUIRE_TARGET
→ SEARCH_LEFT / SEARCH_RIGHT
→ 重新检测到目标
→ STOP
→ 视觉重新稳定
→ 恢复 NAV_TO_TAG
```

同时验证了导航过程中人为遮挡或移走 ID2 后能够重新搜索并恢复导航。

### 2.3 OpenMV 抓取

```text
WAIT_CONFIRM
→ OpenMV 观察
→ 读取物块 u / v
→ ROS service 调整底盘 v
→ 机械臂调整 u
→ 夹取
→ 带物后仰
```

抓取阶段底盘 GPIO 仍由 `chassis_action_node_SH.py` 唯一控制，OpenMV 抓取桥通过 ROS 服务请求底盘微调：

```text
/grasp_v_forward_step
/grasp_v_backward_step
```

### 2.4 自动返航

抓取动作完成并进入带物收纳后，20 秒抓取桥自动发布：

```text
/delivery_done = true
```

状态机随后切换到 ID0，完成返航。

### 2.5 返航后自动放置

返航结束并重新进入 `IDLE` 后：

```text
release_after_return_node_v1.py
→ arm_place_after_return_auto_v1.py
→ 放置物块
→ 松爪
→ 抬起机械臂
→ 回到空载收纳
```

初始 `IDLE` 不会误触发；同一轮任务完成后不会重复放置。

## 3. 关键目录

```text
project/
├── state_machine/
│   └── main_state_target3d.py
├── control/chassis/
│   ├── chassis_action_node_SH.py
│   ├── chassis_common.py
│   ├── micro_motion_module_SH.py
│   ├── forward_module.py
│   ├── backward_module.py
│   ├── waitconfirm_grasp_return_node_v2.py
│   ├── release_after_return_node_v1.py
│   └── arm_place_after_return_auto_v1.py
├── vision/
│   ├── rgbd_pair_gate_v3.py
│   └── target_3d_monitor.py
└── scripts/
    ├── start_v16d_rgbd_pair_fixedres_noimu_parallel20.sh
    ├── check_v16d_warm_ready.sh
    ├── start_control_only_v16d.sh
    ├── send_task2_ack.sh
    └── 其他启动、停止与日志脚本

openmv/
├── car_observe_only_from_main.py
├── calib_uv_only.py
└── car_blue_grasp_full_vcomp_once.py

integration/grasp_bridge/
├── start_grasp_bridge_v2.sh
├── waitconfirm_grasp_return_node_v2.py
└── 安装与说明文件

docs/
└── README_完整闭环启动说明.md
```

## 4. 最短启动顺序

视觉链路尚未启动时：

```bash
cd /home/sunrise/project

VISION_READY_TIMEOUT=70 \
FAST20_STRICT_TARGET=0 \
bash scripts/start_v16d_rgbd_pair_fixedres_noimu_parallel20.sh
```

视觉 warm 后：

```bash
cd /home/sunrise/project

WARM_READY_TIMEOUT=20 \
WARM_STRICT_TARGET=1 \
bash scripts/check_v16d_warm_ready.sh

WARM_READY_TIMEOUT=20 \
WARM_STRICT_TARGET=1 \
bash scripts/start_control_only_v16d.sh
```

启动返航后自动放置节点：

```bash
cd /home/sunrise/project/control/chassis
python3 release_after_return_node_v1.py
```

启动 20 秒抓取桥：

```bash
cd /home/sunrise/V16D_NAV_GRASP_ROS_V2
bash start_grasp_bridge_v2.sh
```

发布任务：

```bash
cd /home/sunrise/project
bash scripts/send_task2_ack.sh
```

完整启动、检查、复位、日志和故障处理请阅读：

```text
docs/README_完整闭环启动说明.md
```

## 5. 当前已知限制

### 5.1 抓取动作成功不等于真实持物成功

OpenMV 输出：

```text
CAR_BLUE_GRASP_FULL_VCOMP_RESULT OK
```

只能证明动作序列执行完成，不能完全证明物块仍夹在夹爪中。当前仍需现场观察，或后续增加压力、限位、电流或二次视觉确认。

### 5.2 20 秒自动返航存在空抓风险

若实际未夹住但动作返回 `OK`，20 秒后仍可能返航。发现空抓时应立即停止抓取桥，禁止发布 `/delivery_done`。

### 5.3 重捕获退出时间偏长

目标重新进入视野后，当前搜索退出与视觉稳定等待时间偏长。该问题将在独立分支中优化：

```text
optimize/reacquire-fast-exit
```

当前成功标签不应直接修改。

### 5.4 FAR_2D 仍需继续做重复性实测

4～4.5 m 外的 FAR_2D 逻辑已经存在，但仍需更多完整闭环测试确认稳定性。

## 6. 版本保护规则

开发板实时目录禁止执行：

```bash
git pull
git reset --hard
git clean -fd
git checkout .
git restore .
```

GitHub 更新只允许在 Ubuntu 虚拟机的隔离副本中进行。

当前成功基线：

```text
v16d-search-nav-grasp-return-place-pass-20260714
```

后续任何优化都应在新分支进行，失败时直接回到该标签。
