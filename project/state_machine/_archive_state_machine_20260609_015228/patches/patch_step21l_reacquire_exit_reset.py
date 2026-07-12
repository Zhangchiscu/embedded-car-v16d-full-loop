#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21l_reacquire_exit_reset.py

修复问题：
  REACQUIRE_TARGET 中已经通过 target3d_callback 扫到 ID2，
  但快速退出到 NAV_TO_TAG 后，又马上触发
  "Initial target id=2 not visible in NAV_TO_TAG"，
  导致小车重新原地搜索。

根因：
  force_exit_reacquire_on_target_hit() 只切 state 和 STOP，
  没有重置 nav_start_time / has_seen_target_once / target_seen_count / FAR_2D hold 窗口。
  因此 NAV_TO_TAG 沿用旧任务启动时间，一进来就可能被初始目标超时逻辑踢回 REACQUIRE。

修复：
  1. callback 快速退出 REACQUIRE 时，重置 NAV_TO_TAG / RETURN_HOME 获取窗口；
  2. 普通 handle_reacquire_target() 轮询退出也同步重置，避免两条路径行为不一致。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

OLD_CALLBACK_BLOCK = "        self.state = return_state\n        self.reset_pulse_wait()\n        self.waiting_after_pulse = False\n        self.arrived_ok_count = 0\n\n        if hasattr(self, 'reacquire_start_time'):\n"
NEW_CALLBACK_BLOCK = "        self.state = return_state\n\n        # Step21L：从 REACQUIRE_TARGET 通过 target3d_callback 快速退出时，\n        # 必须重置“新一轮导航获取窗口”。\n        # 否则 nav_start_time 沿用任务最开始的旧时间，\n        # 一回 NAV_TO_TAG 就会触发 Initial target not visible -> REACQUIRE。\n        now2 = time.time()\n        if return_state == State.NAV_TO_TAG:\n            self.nav_start_time = now2\n            self.has_seen_target_once = True\n            self.target_seen_count = max(self.target_seen_count, self.min_seen_count)\n            self.last_seen_time = now2\n            self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n            self.last_far_2d_cmd_time = 0.0\n        elif return_state == State.RETURN_HOME:\n            self.return_start_time = now2\n            self.has_seen_home_once = True\n            self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n            self.last_seen_time = now2\n            self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n            self.last_far_2d_cmd_time = 0.0\n\n        self.reset_pulse_wait()\n        self.waiting_after_pulse = False\n        self.arrived_ok_count = 0\n\n        if hasattr(self, 'reacquire_start_time'):\n"

OLD_POLLING_BLOCK = '            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.reacquire_start_time = None\n            self.reacquire_return_state = None\n            self.last_wait_log_time = 0.0\n            self.state = return_state\n'
NEW_POLLING_BLOCK = "            # Step21L：普通轮询退出 REACQUIRE 时也重置导航获取窗口，保持和 callback 快速退出一致。\n            now2 = time.time()\n            if return_state == State.NAV_TO_TAG:\n                self.nav_start_time = now2\n                self.last_seen_time = now2\n                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n                self.last_far_2d_cmd_time = 0.0\n            elif return_state == State.RETURN_HOME:\n                self.return_start_time = now2\n                self.last_seen_time = now2\n                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n                self.last_far_2d_cmd_time = 0.0\n\n            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.reacquire_start_time = None\n            self.reacquire_return_state = None\n            self.last_wait_log_time = 0.0\n            self.state = return_state\n"

STARTUP_OLD = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
STARTUP_NEW = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n        self.get_logger().warn('STEP21L ACTIVE: REACQUIRE exit resets NAV/RETURN acquisition window.')\n"


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if new.strip() in text:
        print(f"[OK] {label} already patched.")
        return text
    if old not in text:
        raise RuntimeError(f"anchor not found: {label}")
    return text.replace(old, new, 1)


def patch_startup_log(text: str) -> str:
    if "STEP21L ACTIVE" in text:
        return text
    if STARTUP_OLD in text:
        return text.replace(STARTUP_OLD, STARTUP_NEW, 1)
    return text


def main():
    if not TARGET.exists():
        print(f"[ERROR] target file not found: {TARGET}")
        sys.exit(1)

    text = TARGET.read_text(encoding="utf-8")

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21l_reacquire_exit_reset_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    try:
        text = replace_once(text, OLD_CALLBACK_BLOCK, NEW_CALLBACK_BLOCK, "callback reacquire exit reset")
        text = replace_once(text, OLD_POLLING_BLOCK, NEW_POLLING_BLOCK, "polling reacquire exit reset")
        text = patch_startup_log(text)

        TARGET.write_text(text, encoding="utf-8")
        py_compile.compile(str(TARGET), doraise=True)

    except Exception as exc:
        print(f"[ERROR] patch failed or syntax check failed: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(2)

    print("[OK] Step21L installed successfully.")
    print("[NEXT] restart:")
    print("  tmux kill-session -t target3d_test 2>/dev/null || true")
    print("  cd /home/sunrise/project/scripts && bash start_target3d_closed_loop_tmux.sh")


if __name__ == "__main__":
    main()
