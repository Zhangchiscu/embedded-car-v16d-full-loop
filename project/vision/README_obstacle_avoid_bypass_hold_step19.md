# Step19 bypass-hold 左右避障独立测试节点

## 解决的问题

Step18 的问题是：

```text
避障节点：左绕 / 右绕
AprilTag 导航：立刻重新做目标中心对齐
结果：小车又被拉回障碍物中心线
```

Step19 的核心是：

```text
避障未完成前，不立刻释放给 AprilTag 横向对齐
```

## 动作逻辑

```text
NAV_TO_TAG
前方障碍 STOP/WARN
free_side 连续稳定 3 帧
非 AprilTag 近距离 docking
        ↓
进入 AVOID_BYPASS_LEFT / RIGHT
        ↓
STOP
        ↓
向空侧 SEARCH_LEFT / SEARCH_RIGHT
        ↓
检查 obstacle_state
        ↓
如果仍阻塞：
    继续向原避障侧小转，不释放
如果不阻塞但还没完成最小前进步数：
    FORWARD_STEP
如果连续 CLEAR 且已前进足够：
    STOP
    DONE
    交还 AprilTag 导航
```

## 上传位置

```bash
/home/sunrise/project/vision/obstacle_avoid_bypass_hold_step19.py
```

## 运行前先关闭 Step18

```bash
pkill -f obstacle_avoid_single_step_step18.py 2>/dev/null || true
```

## 运行 Step19

新开一个 MobaXterm 终端：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

cd /home/sunrise/project/vision
python3 obstacle_avoid_bypass_hold_step19.py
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

触发：

```text
AVOID_STEP19 START bypass-hold side=LEFT
```

继续保持绕障，不释放：

```text
AVOID_STEP19 HOLD side=LEFT. Obstacle still blocking...
```

绕障前进：

```text
AVOID_STEP19 BYPASS_FORWARD side=LEFT
AVOID_STEP19 FORWARD_STEP
```

结束：

```text
AVOID_STEP19 DONE. reason=clear_count=...
```

## 调参建议

### 如果还是太早释放，被 AprilTag 拉回

增加：

```bash
python3 obstacle_avoid_bypass_hold_step19.py --ros-args \
  -p min_forward_steps_before_release:=3 \
  -p min_bypass_hold_time:=3.0
```

### 如果一直绕不出去

增大转向次数：

```bash
python3 obstacle_avoid_bypass_hold_step19.py --ros-args \
  -p max_turn_pulses:=7
```

### 如果转得太多

减少转向 settle：

```bash
python3 obstacle_avoid_bypass_hold_step19.py --ros-args \
  -p turn_settle_time:=0.50
```

### 如果 WARN 太敏感

只在 STOP 时触发：

```bash
python3 obstacle_avoid_bypass_hold_step19.py --ros-args \
  -p trigger_on_warn:=false
```

## 通过标准

```text
1. 遇到障碍物后能选择正确 free_side
2. 不会执行一次动作后立刻被 AprilTag 拉回中心线
3. 障碍物仍在前方时继续保持绕障方向
4. 障碍物 CLEAR 后再释放给 AprilTag 导航
5. 靠近 AprilTag 目标板不触发绕障
```
