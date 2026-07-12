# Step21：固定宏动作避障接入状态机

## 已接入的参数

### LEFT

来自已验证的 split-turn 参数：

```text
side = LEFT
first_target_deg = 60.0
second_target_deg = 54.0
lateral_steps = 2
pass_steps = 5
forward_step_wait = 1.05
```

### RIGHT

来自已验证的右侧参数：

```text
side = RIGHT
target_deg = 60.0
lateral_steps = 2
pass_steps = 5
forward_step_wait = 1.50
```

状态机内部写成：

```text
RIGHT:
first_target_deg = 60.0
second_target_deg = 60.0
lateral_steps = 2
pass_steps = 5
forward_step_wait = 1.50
```

## 新增状态

```text
NAV_TO_TAG
→ AVOID_FIXED_BYPASS
→ AVOID_REACQUIRE_TARGET
→ NAV_TO_TAG
```

避障过程中，状态机不会执行普通 AprilTag 横向对齐，因此不会再出现：

```text
刚侧移绕开
→ AprilTag 立刻把车拉回中心线
```

## 触发条件

只在去目标点阶段触发：

```text
state == NAV_TO_TAG
target_id != home_id
/obstacle_state 新鲜
level == STOP 或 WARN
has_obstacle == true
free_side 连续稳定为 LEFT 或 RIGHT
当前 AprilTag z 不小于 0.75m
target_exclusion_active == false
action_hint 不是 TARGET_DOCKING_IGNORE...
```

不在以下阶段触发：

```text
RETURN_HOME
WAIT_CONFIRM
DELIVERY_DONE
SEARCH_HOME
SAFE_STOP
近距离对接区
```

## 安装

把三个文件上传到：

```text
/home/sunrise/project/state_machine/
```

文件包括：

```text
main_state_target3d_step21_fixed_bypass.py
install_step21_fixed_bypass.py
rollback_step21_fixed_bypass.py
```

然后执行：

```bash
cd /home/sunrise/project/state_machine
python3 install_step21_fixed_bypass.py
```

安装脚本会自动备份原文件，例如：

```text
main_state_target3d.py.bak_step21_20260607_213000
```

## 重启系统

```bash
tmux kill-session -t target3d_test 2>/dev/null || true
cd /home/sunrise/project/scripts
bash start_target3d_closed_loop_tmux.sh
```

## 测试前确认

```bash
ros2 topic echo /obstacle_brief
```

应能看到类似：

```text
level=STOP/WARN
free=LEFT/RIGHT
```

同时确认 IMU topic 存在：

```bash
ros2 topic hz /camera/gyro_accel/sample
```

## 开始任务

```bash
ros2 topic pub /task_target std_msgs/msg/Int32 "{data: 2}" --once
```

## 预期日志

在 `5_state` 窗口应看到：

```text
AVOID_FIXED_BYPASS ENTER side=LEFT/RIGHT
AVOID_FIXED_BYPASS FIRST_TURN
AVOID_FIXED_BYPASS LATERAL_FORWARD
AVOID_FIXED_BYPASS SECOND_TURN
AVOID_FIXED_BYPASS PASS_FORWARD
AVOID_FIXED_BYPASS DONE. STATE=AVOID_REACQUIRE_TARGET
AVOID_REACQUIRE_TARGET success ... STATE=NAV_TO_TAG
```

## 如果避障过程中前进被拦截

看 `6_chassis` 窗口是否出现：

```text
CHASSIS OBSTACLE FORWARD BLOCK
```

如果出现，说明底盘层的障碍物前进保护挡住了宏动作，需要下一步给 `AVOID_FIXED_BYPASS` 加白名单或临时允许宏动作前进。

## 回滚

```bash
cd /home/sunrise/project/state_machine
python3 rollback_step21_fixed_bypass.py
```
