# Step18 单步式左右避障测试节点

## 目标

在 Step17 已确认 `free_side=LEFT/RIGHT` 判断基本正确后，做第一版自动单步避障。

该节点不修改状态机文件，是独立测试节点；发现异常，直接 `Ctrl+C` 关闭即可。

## 动作逻辑

```text
robot_state = NAV_TO_TAG
obstacle_state level = STOP/WARN
free_side 连续稳定 >= 3 帧
不处于 AprilTag 近距离 docking
        ↓
STOP
        ↓
SEARCH_LEFT / SEARCH_RIGHT 一小步
        ↓
STOP 等待
        ↓
FORWARD_STEP 一步
        ↓
STOP
        ↓
冷却 2.2s，交还 AprilTag 状态机
```

## 上传位置

```bash
/home/sunrise/project/vision/obstacle_avoid_single_step_step18.py
```

## 运行

新开一个 MobaXterm 终端运行，不要写进 tmux 启动脚本：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

cd /home/sunrise/project/vision
python3 obstacle_avoid_single_step_step18.py
```

## 安全边界

只在以下情况触发：

```text
robot_state=NAV_TO_TAG
target_id_for_avoid=2
obstacle_state fresh
level=STOP/WARN
free_side=LEFT 或 RIGHT
free_side 连续稳定 3 帧
非 docking close 阶段
```

不会在以下状态触发：

```text
WAIT_CONFIRM
RETURN_HOME
SEARCH_HOME
REACQUIRE_TARGET
IDLE
SAFE_STOP
AprilTag 近距离 docking
```

## 预期日志

触发前：

```text
AVOID_STEP18 READY side=LEFT
```

触发后：

```text
AVOID_STEP18 START side=LEFT
AVOID_STEP18 TURN side=LEFT, cmd=SEARCH_LEFT
AVOID_STEP18 FORWARD_STEP after side turn
AVOID_STEP18 FINAL_STOP
AVOID_STEP18 DONE
```

## 测试顺序

### 1. 空场

预期不触发：

```text
AVOID_STEP18 IDLE. no trigger obstacle
```

### 2. 前方障碍，左侧空

预期：

```text
side=LEFT
SEARCH_LEFT
FORWARD_STEP
```

### 3. 前方障碍，右侧空

预期：

```text
side=RIGHT
SEARCH_RIGHT
FORWARD_STEP
```

### 4. 靠近 AprilTag 目标板

预期不触发自动避障：

```text
DOCKING_CLOSE_SUPPRESSED
```

## 如果动作幅度太大或太小

先不要改状态机，只调这个独立节点的参数。

例如缩短转向：

```bash
python3 obstacle_avoid_single_step_step18.py --ros-args \
  -p turn_wait_time:=0.55
```

如果转得太少：

```bash
python3 obstacle_avoid_single_step_step18.py --ros-args \
  -p turn_wait_time:=0.95
```

如果太容易触发：

```bash
python3 obstacle_avoid_single_step_step18.py --ros-args \
  -p trigger_on_warn:=false
```
