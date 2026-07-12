#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_reacquire_callback_interrupt_step15.py

Step15：修复“原地旋转搜索时已经扫到 ID，但小车还要转好几次才停下来”的问题。

核心：
  不再只依赖 loop 中的 REACQUIRE_TARGET 判断。
  在 target3d_callback 收到当前目标 ID 的那一瞬间，直接抢占退出 REACQUIRE_TARGET。

只修改：
  /home/sunrise/project/state_machine/main_state_target3d.py

效果：
  REACQUIRE_TARGET 中识别到当前 target_id：
    -> 立即 publish STOP
    -> 退出 REACQUIRE_TARGET
    -> 0.45s stop settle
    -> 再进入 NAV_TO_TAG / RETURN_HOME 正常导航
"""

from pathlib import Path
import shutil
import time
import re

STATE = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
METHOD_CODE = '    def force_exit_reacquire_on_target_hit(self, t, source: str = \'target3d_callback\'):\n        """\n        Step15: REACQUIRE_TARGET 搜索中，只要 target_3d_callback 收到当前目标，\n        立即抢占退出搜索态，并先 STOP 一个短暂 settle 窗口。\n\n        解决现象：\n          相机已经扫到 ID，UI last_target_3d_update 已刷新，\n          但小车还继续原地旋转几次才停下。\n\n        原因：\n          REACQUIRE_TARGET 的搜索命令是周期脉冲；\n          目标恢复时如果只等 loop 下一轮处理，或底盘还在执行上一条 SEARCH，\n          实车会出现明显滞后。\n\n        策略：\n          当前目标一恢复：\n            1. 立即切回 reacquire_return_state；\n            2. 立即发布 STOP；\n            3. 设置 0.45s stop settle，避免上一条 SEARCH 拖尾；\n            4. 下一轮再由 NAV_TO_TAG / RETURN_HOME 正常决策。\n        """\n        if self.state != State.REACQUIRE_TARGET:\n            return False\n\n        if t is None:\n            return False\n\n        try:\n            tid = int(t.get(\'id\', -999))\n            valid = bool(t.get(\'valid\', False))\n        except Exception:\n            return False\n\n        if (not valid) or tid != int(self.target_id):\n            return False\n\n        try:\n            if int(self.target_id) == 0 and hasattr(State, \'RETURN_HOME\'):\n                default_return_state = State.RETURN_HOME\n            else:\n                default_return_state = State.NAV_TO_TAG\n        except Exception:\n            default_return_state = State.NAV_TO_TAG\n\n        return_state = getattr(self, \'reacquire_return_state\', default_return_state)\n        if not isinstance(return_state, State):\n            return_state = default_return_state\n\n        self.state = return_state\n        self.reset_pulse_wait()\n        self.waiting_after_pulse = False\n        self.arrived_ok_count = 0\n\n        if hasattr(self, \'reacquire_start_time\'):\n            self.reacquire_start_time = None\n        if hasattr(self, \'last_reacquire_cmd_time\'):\n            self.last_reacquire_cmd_time = 0.0\n        if hasattr(self, \'reacquire_backoff_steps_done\'):\n            self.reacquire_backoff_steps_done = 0\n\n        duration = float(getattr(self, \'reacquire_hit_stop_duration\', 0.45))\n        self.reacquire_hit_stop_until = time.time() + duration\n\n        # 立即抢占搜索命令。底盘会执行 STOP；下一轮 loop 的 settle 窗口继续补 STOP。\n        self.publish_cmd(\'STOP\')\n\n        try:\n            x = float(t.get(\'x\', float(\'nan\')))\n            z = float(t.get(\'z\', float(\'nan\')))\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET CALLBACK HIT: source={source}, \'\n                f\'found target_id={tid}, X={x:.3f}, Z={z:.3f}. \'\n                f\'STOP settle {duration:.2f}s, return to {self.state.name}.\'\n            )\n        except Exception:\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET CALLBACK HIT: source={source}, \'\n                f\'found target_id={tid}. STOP settle {duration:.2f}s, \'\n                f\'return to {self.state.name}.\'\n            )\n\n        return True\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_reacquire_callback_interrupt_step15_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_params(s: str) -> str:
    if "self.reacquire_hit_stop_duration" in s:
        return s

    insert = """        # Step15: REACQUIRE_TARGET 中一旦 target_3d_callback 扫到目标，立即 STOP settle。\n        self.reacquire_hit_stop_duration = 0.45\n        self.reacquire_hit_stop_until = 0.0\n"""

    anchors = [
        "        self.last_reacquire_cmd_time = 0.0\n",
        "        self.reacquire_start_time = None\n",
        "        self.current_target3d = None\n",
    ]
    for anchor in anchors:
        if anchor in s:
            return s.replace(anchor, anchor + insert, 1)

    # 找不到也不强行失败，方法里有 getattr 默认值。
    return s


def insert_method(s: str) -> str:
    if "def force_exit_reacquire_on_target_hit" in s:
        return s

    # 放在 try_exit_reacquire_if_target_seen 后面；没有则放 loop 前。
    if "    def try_exit_reacquire_if_target_seen" in s:
        pos = s.find("    def try_exit_reacquire_if_target_seen")
        next_def = s.find("\n    def ", pos + 5)
        if next_def != -1:
            return s[:next_def+1] + METHOD_CODE + s[next_def+1:]

    anchor = "    def loop(self):\n"
    if anchor not in s:
        raise RuntimeError("找不到 def loop(self)，无法插入 force_exit_reacquire_on_target_hit")
    return s.replace(anchor, METHOD_CODE + anchor, 1)


def patch_target3d_callback(s: str) -> str:
    if "force_exit_reacquire_on_target_hit(t, source='target3d_callback')" in s:
        return s

    # 限定在 target3d_callback 内部找 self.current_target3d = t。
    cb_start = s.find("    def target3d_callback")
    if cb_start == -1:
        raise RuntimeError("找不到 def target3d_callback")

    cb_end = s.find("\n    def ", cb_start + 5)
    if cb_end == -1:
        cb_end = len(s)

    block = s[cb_start:cb_end]
    anchor = "        self.current_target3d = t\n"
    if anchor not in block:
        raise RuntimeError("target3d_callback 中找不到 self.current_target3d = t")

    insert = anchor + """\n        # Step15: 搜索态中一旦 callback 收到当前目标，立即抢占退出 REACQUIRE_TARGET。\n        if self.force_exit_reacquire_on_target_hit(t, source='target3d_callback'):\n            return\n"""

    block2 = block.replace(anchor, insert, 1)
    return s[:cb_start] + block2 + s[cb_end:]


def patch_loop_settle(s: str) -> str:
    if "REACQUIRE_CALLBACK_STOP_SETTLE" in s:
        return s

    anchor = "    def loop(self):\n"
    idx = s.find(anchor)
    if idx == -1:
        raise RuntimeError("找不到 def loop(self)")

    insert_pos = idx + len(anchor)
    guard = """        # REACQUIRE_CALLBACK_STOP_SETTLE\n        # target_3d_callback 刚刚扫到目标并退出 REACQUIRE 后，先保持短暂 STOP，\n        # 避免上一条 SEARCH_LEFT/RIGHT 脉冲拖尾。\n        if time.time() < float(getattr(self, 'reacquire_hit_stop_until', 0.0)):\n            self.publish_cmd('STOP')\n            return\n\n"""
    return s[:insert_pos] + guard + s[insert_pos:]


def patch_hard_exit_settle(s: str) -> str:
    # 如果 Step14 已存在，把 HARD EXIT 也补 stop settle，避免 loop 分支退出后仍拖尾。
    if "REACQUIRE_HARD_EXIT_STOP_SETTLE" in s:
        return s
    if "REACQUIRE_TARGET HARD EXIT" not in s:
        return s

    old = "        self.publish_cmd('STOP')\n\n        try:\n            x = float(t.get('x', float('nan')))\n"
    new = """        # REACQUIRE_HARD_EXIT_STOP_SETTLE\n        self.reacquire_hit_stop_until = time.time() + float(getattr(self, 'reacquire_hit_stop_duration', 0.45))\n        self.publish_cmd('STOP')\n\n        try:\n            x = float(t.get('x', float('nan')))\n"""
    if old in s:
        return s.replace(old, new, 1)

    return s


def main():
    if not STATE.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {STATE}")

    backup = backup_file(STATE)

    s = STATE.read_text(encoding="utf-8")
    s = ensure_params(s)
    s = insert_method(s)
    s = patch_target3d_callback(s)
    s = patch_loop_settle(s)
    s = patch_hard_exit_settle(s)
    STATE.write_text(s, encoding="utf-8")

    print("[OK] Step15 REACQUIRE callback interrupt 补丁已写入")
    print(f"[OK] backup: {backup}")
    print("[OK] target3d_callback 中看到当前目标会立即 STOP 并退出 REACQUIRE_TARGET")
    print("[OK] 退出后会保持约 0.45s STOP settle，减少旋转拖尾")


if __name__ == "__main__":
    main()
