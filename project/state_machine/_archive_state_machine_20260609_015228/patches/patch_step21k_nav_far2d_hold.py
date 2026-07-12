#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21k_nav_far2d_hold.py

修复问题：
  NAV_TO_TAG 远距离阶段已经二维看到 ID2，并执行 FAR_2D_CORRECT_RIGHT/LEFT 后，
  因为 /target_3d 短暂不新鲜，状态机马上触发
  "Initial target id=2 not visible in NAV_TO_TAG" 并回到 REACQUIRE_TARGET。

修复原则：
  3D 无效 != 目标丢失。
  只要刚刚 FAR_2D 微调过，或刚刚二维看见过当前 ID，就保持 NAV_TO_TAG，
  STOP 等新图像恢复，不准立刻 REACQUIRE。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

HOLD_INSERT = "\n        # Step21K：FAR_2D 刚发出微调/前进后，给视觉链路一个恢复窗口。\n        # 否则底盘动作刚执行完，/target_3d 可能短暂无效，NAV_TO_TAG 会误判为目标丢失并重新 REACQUIRE。\n        self.last_far_2d_active_time = now\n        self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now + 1.40)\n\n"
OLD_INITIAL_BRANCH = "                if not self.has_seen_target_once:\n                    # 初始阶段如果还没看到目标，不再无限原地等待；\n                    # 等待少量时间后进入 REACQUIRE_TARGET，原地旋转搜索当前 target_id。\n                    self.log_waiting(f'Waiting for target id={self.target_id} in /target_3d...')\n                    if self.nav_start_time is not None and time.time() - self.nav_start_time > self.lost_timeout:\n                        self.start_reacquire(\n                            State.NAV_TO_TAG,\n                            f'Initial target id={self.target_id} not visible in NAV_TO_TAG'\n                        )\n                    return\n"
NEW_INITIAL_BRANCH = "                if not self.has_seen_target_once:\n                    # Step21K：远距离阶段不能把“3D 暂时无效”直接判成“目标丢失”。\n                    # 如果刚刚执行过 FAR_2D 微调，或者二维 AprilTag 刚刚看见过当前 id，\n                    # 先保持 NAV_TO_TAG 并 STOP 等新图像，避免反复被踢回 REACQUIRE_TARGET。\n                    now = time.time()\n                    hold_until = float(getattr(self, 'far_2d_hold_until', 0.0))\n                    recently_far2d = now < hold_until\n\n                    recently_2d_same = False\n                    try:\n                        d = self.current_detection2d or {}\n                        recently_2d_same = (\n                            int(d.get('id', -999999)) == int(self.target_id)\n                            and self.last_detection2d_time is not None\n                            and (now - self.last_detection2d_time) <= max(float(self.detection2d_timeout), 1.40)\n                        )\n                    except Exception:\n                        recently_2d_same = False\n\n                    if recently_far2d or recently_2d_same:\n                        self.publish_cmd('STOP')\n                        self.log_waiting(\n                            f'Initial target id={self.target_id} temporarily lacks valid /target_3d '\n                            f'after FAR_2D/2D sighting; hold NAV_TO_TAG instead of REACQUIRE.'\n                        )\n                        return\n\n                    # 初始阶段如果还没看到目标，不再无限原地等待；\n                    # 等待少量时间后进入 REACQUIRE_TARGET，原地旋转搜索当前 target_id。\n                    self.log_waiting(f'Waiting for target id={self.target_id} in /target_3d...')\n                    if self.nav_start_time is not None and now - self.nav_start_time > self.lost_timeout:\n                        self.start_reacquire(\n                            State.NAV_TO_TAG,\n                            f'Initial target id={self.target_id} not visible in NAV_TO_TAG'\n                        )\n                    return\n"
STARTUP_OLD = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
STARTUP_NEW = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n        self.get_logger().warn('STEP21K ACTIVE: NAV_TO_TAG holds after FAR_2D/2D sighting; no immediate REACQUIRE.')\n"


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if new.strip() in text:
        print(f"[OK] {label} already patched.")
        return text
    if old not in text:
        raise RuntimeError(f"anchor not found: {label}")
    return text.replace(old, new, 1)


def patch_far2d_hold(text: str) -> str:
    if "Step21K：FAR_2D 刚发出微调/前进后" in text:
        print("[OK] FAR_2D hold already patched.")
        return text

    start = text.find("    def handle_far_2d_guidance(self, return_state: State")
    if start < 0:
        raise RuntimeError("cannot find handle_far_2d_guidance")

    anchor = "        cmd, err_px, phase = self.decide_far_2d_cmd()\n\n"
    pos = text.find(anchor, start)
    if pos < 0:
        raise RuntimeError("cannot find FAR_2D cmd anchor")

    insert_pos = pos + len(anchor)
    return text[:insert_pos] + HOLD_INSERT + text[insert_pos:]


def patch_startup_log(text: str) -> str:
    if "STEP21K ACTIVE" in text:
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
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21k_nav_far2d_hold_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    try:
        text = patch_far2d_hold(text)
        text = replace_once(text, OLD_INITIAL_BRANCH, NEW_INITIAL_BRANCH, "initial NAV_TO_TAG reacquire guard")
        text = patch_startup_log(text)

        TARGET.write_text(text, encoding="utf-8")
        py_compile.compile(str(TARGET), doraise=True)

    except Exception as exc:
        print(f"[ERROR] patch failed or syntax check failed: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(2)

    print("[OK] Step21K installed successfully.")
    print("[NEXT] restart:")
    print("  tmux kill-session -t target3d_test 2>/dev/null || true")
    print("  cd /home/sunrise/project/scripts && bash start_target3d_closed_loop_tmux.sh")


if __name__ == "__main__":
    main()
