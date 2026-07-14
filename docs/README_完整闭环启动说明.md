# V16D 完整闭环启动说明

> 适用闭环：原地搜索目标 → ID2 导航 → OpenMV 抓取 → 20 秒后返航 → ID0 → 自动放置 → 空载收纳  
> 当前基线标签：`v16d-search-nav-grasp-return-place-pass-20260714`

---

## 1. 启动前现场检查

确认：

```text
1. Gemini 336 USB 已连接；
2. OpenMV USB 已连接；
3. 机械臂控制板 /dev/ttyUSB0 存在；
4. ID2 位于去程目标区域；
5. ID0 位于返航目标区域；
6. 蓝色物块位于抓取区域；
7. 机械臂为空载后仰收纳，夹爪松开；
8. 小车周围无人员和障碍物；
9. 现场有人监控抓取是否真实成功。
```

检查 USB：

```bash
lsusb | grep -Ei "2bc5|orbbec|gemini" \
  || echo "ERROR: ORBBEC USB NOT FOUND"

ls -l /dev/ttyACM* 2>/dev/null \
  || echo "ERROR: OPENMV SERIAL NOT FOUND"

ls -l /dev/ttyUSB0 \
  || echo "ERROR: ARM SERIAL NOT FOUND"
```

检查串口占用：

```bash
echo "========== OPENMV SERIAL USERS =========="
fuser -v /dev/ttyACM0 /dev/ttyACM1 2>/dev/null || true

echo "========== ARM SERIAL USERS =========="
fuser -v /dev/ttyUSB0 2>/dev/null || true
```

---

## 2. 冷启动视觉链路

仅在 ROS2 节点为空、相机与视觉链路完全未启动时执行：

```bash
cd /home/sunrise/project

VISION_READY_TIMEOUT=70 \
FAST20_STRICT_TARGET=0 \
bash scripts/start_v16d_rgbd_pair_fixedres_noimu_parallel20.sh
```

### 2.1 冷启动超时说明

当前 Gemini 336 冷启动可能超过 70 秒。即使脚本输出：

```text
FAIL RAW_COLOR timeout
```

也不要立即重复启动。等待：

```bash
sleep 15
```

再检查：

```bash
timeout 8 ros2 topic echo \
  /camera/color/image_raw \
  --once \
  --field header \
  || echo "NO_COLOR"

timeout 8 ros2 topic echo \
  /camera/depth/image_raw \
  --once \
  --field header \
  || echo "NO_DEPTH"

timeout 8 ros2 topic echo \
  /camera/rgbd_pair/status \
  --once \
  --full-length \
  || echo "NO_RGBD_PAIR"

ros2 node list | grep -Ei \
"camera|rgbd|apriltag|target"
```

必须存在：

```text
/camera/camera
/rgbd_pair_gate_node
/apriltag
/target_3d_monitor
```

RGB-D 状态应包含：

```json
"ok": true,
"reason": "paired"
```

---

## 3. 每轮任务前切换目标为 ID2

返航结束后，`target_3d_monitor` 可能仍跟踪 ID0。每次新任务前执行：

```bash
cd /home/sunrise/project

for i in $(seq 1 10); do
    ros2 topic pub --once \
      /target_3d_target_id \
      std_msgs/msg/Int32 \
      "{data: 2}" \
      >/dev/null
    sleep 0.3
done

sleep 5
```

检查：

```bash
timeout 15 ros2 topic echo \
  /target_3d \
  --once \
  --full-length \
  || echo "NO_TARGET3D_AFTER_FORCE_ID2"
```

输出应包含：

```json
"id": 2,
"target_id": 2,
"active_target_id": 2
```

---

## 4. warm-ready 检查

若准备测试正常导航，应让 ID2 位于 Gemini 视野内：

```bash
cd /home/sunrise/project

WARM_READY_TIMEOUT=20 \
WARM_STRICT_TARGET=1 \
bash scripts/check_v16d_warm_ready.sh

echo "========== VISION MODE =========="
cat /tmp/v16d_vision_mode.txt
```

允许：

```text
THREE_D_READY
```

或远距离时：

```text
FAR_2D_REQUIRED
```

必须出现：

```text
V16D WARM READY PASS
```

### 4.1 测试“初始无目标搜索”

若本轮专门测试初始无 ID2 时的原地搜索，不应让严格目标检查阻止状态机启动。应先确认相机、RGB-D、AprilTag 和 target3d 节点存在，再根据当前测试脚本使用非严格模式或独立启动状态机与底盘。

不要因为 ID2 不在视野内而反复重启相机。

---

## 5. 启动控制层

```bash
cd /home/sunrise/project

WARM_READY_TIMEOUT=20 \
WARM_STRICT_TARGET=1 \
bash scripts/start_control_only_v16d.sh
```

成功输出：

```text
[OK] chassis node running
[OK] state machine running
V16D CONTROL ONLY PASS
```

检查：

```bash
ros2 node list | grep -E \
"main_state_node|chassis_action_node"

ros2 service list | grep -E \
"^/grasp_v_forward_step$|^/grasp_v_backward_step$"

ros2 topic echo \
  /robot_state \
  --once \
  --field data
```

正常应看到：

```text
/main_state_node
/chassis_action_node
/grasp_v_forward_step
/grasp_v_backward_step
IDLE
```

---

## 6. 启动返航后自动放置节点

新终端执行：

```bash
cd /home/sunrise/project/control/chassis

python3 release_after_return_node_v1.py
```

正常启动：

```text
ReleaseAfterReturnNode V1 started
robot_state: None -> IDLE
```

初始 `IDLE` 不应触发机械臂动作。

检查只运行一个实例：

```bash
ros2 node list | grep release_after_return_node
```

正常仅有：

```text
/release_after_return_node
```

---

## 7. 启动 20 秒抓取桥

新终端执行：

```bash
cd /home/sunrise/V16D_NAV_GRASP_ROS_V2

bash start_grasp_bridge_v2.sh
```

检查：

```bash
ros2 node list | grep -x \
"/waitconfirm_grasp_return_node"
```

查看最新日志：

```bash
LATEST_BRIDGE_LOG=$(
  ls -1t /home/sunrise/project/logs/*waitconfirm_grasp_return_v2.log \
  2>/dev/null | head -n 1
)

echo "LATEST_BRIDGE_LOG=$LATEST_BRIDGE_LOG"

tail -60 "$LATEST_BRIDGE_LOG"
```

正常日志：

```text
GRASP_BRIDGE_STATUS {"stage": "READY"}
waiting for WAIT_CONFIRM
post_stow_delay_s=20.0
```

---

## 8. 建议打开的监控终端

### 8.1 状态机

```bash
ros2 topic echo /robot_state
```

### 8.2 抓取桥

```bash
LATEST_BRIDGE_LOG=$(
  ls -1t /home/sunrise/project/logs/*waitconfirm_grasp_return_v2.log \
  | head -n 1
)

tail -F "$LATEST_BRIDGE_LOG"
```

### 8.3 自动放置节点

保持该节点前台运行：

```bash
cd /home/sunrise/project/control/chassis
python3 release_after_return_node_v1.py
```

重点观察：

```text
Return finished and IDLE reached. Start arm release/place action.
ARM_PLACE_AFTER_RETURN_AUTO_RESULT OK
RELEASE_AFTER_RETURN_RESULT OK
```

---

## 9. 发布任务

```bash
cd /home/sunrise/project

bash scripts/send_task2_ack.sh
```

正常输出：

```text
[PUB] /task_target=2 #1
[ACK] robot_state=NAV_TO_TAG
[OK] task_target=2 accepted by state machine
```

---

## 10. 预期状态流

```text
IDLE
→ NAV_TO_TAG
→ WAIT_TARGET_VISIBLE / REACQUIRE_TARGET（需要时）
→ SEARCH_LEFT / SEARCH_RIGHT（需要时）
→ 重新发现 ID2
→ NAV_TO_TAG
→ APPROACH
→ FINAL_ALIGN
→ WAIT_CONFIRM
→ GRASP_WORKER_START
→ OpenMV observe
→ V_ADJUST
→ FULL_GRASP
→ GRASP_OK_ARM_STOWED
→ POST_STOW_DELAY_START
→ 等待 20 秒
→ DELIVERY_DONE_PUBLISHED
→ WAIT_HOME_VISIBLE
→ SEARCH_HOME
→ RETURN_HOME
→ IDLE
→ release_after_return_node_v1.py 触发
→ arm_place_after_return_auto_v1.py
→ RELEASE_OPEN
→ STOW_EMPTY
```

---

## 11. 20 秒内必须进行的真实夹取检查

当前系统没有可靠的持物传感器。只有同时满足：

```text
1. 日志出现 GRASP_OK_ARM_STOWED；
2. 人眼确认物块真实在夹爪中；
```

才允许自动返航继续。

若未夹住，必须在 20 秒内执行：

```bash
pkill -TERM -f "[w]aitconfirm_grasp_return_node_v2.py" \
  2>/dev/null || true

ros2 topic pub --once \
  /nav_cmd \
  std_msgs/msg/String \
  "{data: 'STOP'}"
```

不要发布：

```text
/delivery_done=true
```

状态机会继续停留在 `WAIT_CONFIRM`，可原地处理抓取问题。

---

## 12. 成功判据

一次完整闭环必须同时满足：

```text
1. 原地搜索时能够重新发现 ID2；
2. 搜索停止后能够恢复导航；
3. 到达 ID2 并进入 WAIT_CONFIRM；
4. OpenMV 能读取目标 u / v；
5. 底盘 v 调整方向正确；
6. 机械臂完成抓取；
7. 物块实际夹在夹爪中；
8. 机械臂完成带物后仰；
9. 20 秒后发布 /delivery_done；
10. 小车返回 ID0；
11. robot_state 回到 IDLE；
12. 自动放置节点只触发一次；
13. 物块成功放下；
14. 机械臂回到 STOW_EMPTY。
```

---

## 13. 一轮结束后的复位

确认：

```bash
ros2 topic echo \
  /robot_state \
  --once \
  --field data
```

应为：

```text
IDLE
```

自动放置成功后，机械臂应已经处于空载收纳：

```text
S5 = 1300
```

重新摆放蓝色物块后，下一轮再次执行：

```text
切回 ID2
→ warm-ready
→ 确认控制节点与桥节点
→ 发布任务
```

---

## 14. 常见故障

### 14.1 target_3d not alive

最常见原因：上一轮仍跟踪 ID0。

处理：

```bash
for i in $(seq 1 10); do
    ros2 topic pub --once \
      /target_3d_target_id \
      std_msgs/msg/Int32 \
      "{data: 2}" >/dev/null
    sleep 0.3
done

sleep 5
```

### 14.2 OpenMV 图像传感器未识别

错误：

```text
Failed to detect the image sensor or image sensor is detached
```

处理：

```text
停止抓取桥
→ 拔掉 OpenMV USB
→ 等待 5 秒
→ 重新插入
→ 等待 5～10 秒
→ 检查 /dev/ttyACM*
```

### 14.3 control-only 报没有 ID2

若正常导航测试，重新摆正 ID2 并重跑 warm-ready。

若测试初始无目标搜索，不应使用严格目标检查阻止状态机启动。

### 14.4 搜索找到目标后等待过长

当前这是已知问题。不要直接修改成功标签。应在新分支：

```text
optimize/reacquire-fast-exit
```

中优化：

```text
2D 重新发现目标后立即 STOP
→ 专用短沉降
→ 少量 3D 稳定帧
→ 恢复导航
```

---

## 15. 紧急停止

### 15.1 抓取桥

```bash
pkill -TERM -f "[w]aitconfirm_grasp_return_node_v2.py" \
  2>/dev/null || true
```

### 15.2 底盘

```bash
ros2 topic pub --once \
  /nav_cmd \
  std_msgs/msg/String \
  "{data: 'STOP'}"
```

### 15.3 机械臂

```bash
python3 - <<'PY'
import time
import serial

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.2)
time.sleep(0.3)
ser.write(b"$DST!")
ser.flush()
ser.close()

print("[STOP] arm stopped")
PY
```

---

## 16. GitHub 与版本保护

仓库：

```text
https://github.com/Zhangchiscu/embedded-car-v16d-full-loop
```

成功分支：

```text
baseline/search-nav-grasp-return-place-20260714
```

成功标签：

```text
v16d-search-nav-grasp-return-place-pass-20260714
```

开发板实时目录禁止执行 Git 回滚、清理或拉取命令。GitHub 更新只在 Ubuntu 虚拟机隔离副本中完成。
