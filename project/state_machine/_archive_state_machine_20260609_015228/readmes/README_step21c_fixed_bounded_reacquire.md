# Step21C FIXED：修复连续旋转与 SAFE_STOP

## 为什么要用 FIXED 版

上一版 `patch_step21c_bounded_reacquire.py` 把转义后的三引号写进了 `main_state_target3d.py`，导致：

```text
SyntaxError: unexpected character after line continuation character
```

安装脚本已经自动回滚，所以当前主状态机应该仍可运行。本版不再插入三引号 docstring，只插入普通注释。

## 安装

上传到：

```text
/home/sunrise/project/state_machine/
```

执行：

```bash
cd /home/sunrise/project/state_machine
python3 patch_step21c_bounded_reacquire_FIXED.py
```

重启：

```bash
tmux kill-session -t target3d_test 2>/dev/null || true
cd /home/sunrise/project/scripts
bash start_target3d_closed_loop_tmux.sh
```

## 预期修复

固定绕障完成后：

```text
LEFT bypass  后优先 SEARCH_RIGHT
RIGHT bypass 后优先 SEARCH_LEFT
```

并且：

```text
最多 8 个搜索脉冲 / 10 秒
OUT_OF_RANGE / DEPTH_INVALID 不算重捕获成功
搜索失败后 STOP 并回到 NAV_TO_TAG 等待目标，不直接 SAFE_STOP
```

## 回滚

```bash
cd /home/sunrise/project/state_machine
python3 rollback_step21c_fixed_bounded_reacquire.py
```
