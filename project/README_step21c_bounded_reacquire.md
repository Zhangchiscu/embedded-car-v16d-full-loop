# Step21C：修复固定绕障后的连续旋转与 SAFE_STOP

## 当前现象

固定宏动作已经执行完：

```text
AVOID_FIXED_BYPASS DONE. STATE=AVOID_REACQUIRE_TARGET
```

之后状态机进入：

```text
AVOID_REACQUIRE_TARGET: SEARCH_LEFT ...
```

然后持续旋转。中途即使看到 ID2，也可能是：

```text
X=-3.79m, Z=4.58m
distance_stage=OUT_OF_RANGE
```

这种数据不能用于恢复导航。原逻辑把它当作 success，回到 NAV_TO_TAG 后又因为 OUT_OF_RANGE / lost too long 进入 SAFE_STOP。

## 修复内容

1. 不再固定 `SEARCH_LEFT`。
   - 左绕后优先 `SEARCH_RIGHT`
   - 右绕后优先 `SEARCH_LEFT`

2. 不再无限旋转。
   - 最多 8 个搜索脉冲
   - 最多 10 秒

3. 只接受可用 `/target_3d`：
   - id 正确
   - valid=true
   - x/z 有限
   - distance_stage 不是 DEPTH_INVALID / OUT_OF_RANGE
   - 0.20 <= z <= 3.20
   - abs(x) <= 1.20

4. 搜索失败后：
   - STOP
   - 回到 NAV_TO_TAG 等待目标
   - 不直接 SAFE_STOP

## 安装

上传到：

```text
/home/sunrise/project/state_machine/
```

执行：

```bash
cd /home/sunrise/project/state_machine
python3 patch_step21c_bounded_reacquire.py
```

重启：

```bash
tmux kill-session -t target3d_test 2>/dev/null || true
cd /home/sunrise/project/scripts
bash start_target3d_closed_loop_tmux.sh
```

## 测试时观察

`5_state` 应看到：

```text
AVOID_FIXED_BYPASS DONE. STATE=AVOID_REACQUIRE_TARGET
AVOID_REACQUIRE_TARGET: SEARCH_RIGHT/SEARCH_LEFT, pulse=...
```

不应再连续转几圈。

如果仍然无法恢复目标，会看到：

```text
AVOID_REACQUIRE_TARGET bounded search ended ... STATE=NAV_TO_TAG waiting target
```

而不是直接 SAFE_STOP。

## 仍需注意

如果 `6_chassis` 里继续出现：

```text
CHASSIS OBSTACLE FORWARD BLOCK: cmd=FORWARD_STEP
```

说明固定宏动作前进阶段被底盘安全层拦截了。那是另一个问题，需要下一步给 `AVOID_FIXED_BYPASS` 加底盘白名单。
