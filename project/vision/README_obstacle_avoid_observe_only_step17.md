# Step17 左右避障 observe-only 决策验证

## 目标

只验证“遇到障碍物后，系统判断左边可走还是右边可走是否可靠”。

这个节点不发布 `/nav_cmd`，不会控制小车。

## 上传位置

```bash
/home/sunrise/project/vision/obstacle_avoid_observe_only_step17.py
```

## 运行

新开一个 MobaXterm 终端：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

cd /home/sunrise/project/vision
python3 obstacle_avoid_observe_only_step17.py
```

## 测试场景

### 1. 无障碍物

预期：

```text
decision=IGNORE
case=CLEAR_OR_NOT_BLOCKING
```

### 2. 正前方障碍，左侧空

预期连续出现：

```text
decision=WOULD_TURN_LEFT
free_side=LEFT
```

### 3. 正前方障碍，右侧空

预期连续出现：

```text
decision=WOULD_TURN_RIGHT
free_side=RIGHT
```

### 4. 左右都被堵

预期：

```text
decision=BLOCKED_STOP
free_side=BLOCKED
```

### 5. 靠近 AprilTag 目标板

预期：

```text
case=DOCKING_CLOSE
decision=IGNORE
```

说明目标板/底座不会触发左右绕障。

## 通过标准

```text
1. 无障碍时不报 WOULD_TURN
2. 前方障碍时 free_side 判断基本稳定
3. 左右方向连续 3 帧以上一致
4. AprilTag 近距离 docking 不触发避障决策
5. 整个过程不影响状态机和底盘
```

## 下一步

Step17 通过后，再做 Step18：单步式左右避障。

```text
STOP
→ 根据 free_side 小角度转向一次
→ FORWARD_STEP 一次
→ STOP
→ 回 AprilTag 导航
```
