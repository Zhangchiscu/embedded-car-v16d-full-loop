#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21n_reacquire_2d_fast_exit.py

最小修复：
  REACQUIRE_TARGET 阶段偶发“相机已经看见当前目标 ID，但小车还多原地转一圈”。

根因：
  现有 force_exit_reacquire_on_target_hit() 只在 /target_3d valid=True 时退出。
  但远距离经常是：
      2D 已看到 ID2/ID0
      observe_only 有 u/v
      depth invalid / valid=False
  此时原代码不会退出 REACQUIRE，只能等下一次有效 3D 或下一轮状态机判断，所以会多转一圈。

修改：
  1. target3d_callback 中，只要 observe_only 看到当前 target_id，就退出 REACQUIRE；
  2. detections2d_callback 中，只要 /detections 看到当前 target_id，也退出 REACQUIRE；
  3. 退出后给 0.30s STOP settle，并设置 far_2d_hold_until，让 FAR_2D 接管；
  4. 不改导航阈值、不改避障、不改底盘。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

TARGET3D_OBSERVE_REACQUIRE_EXIT = "\n        # Step21N：REACQUIRE_TARGET 中只要 observe_only 看到当前目标 ID，\n        # 即使 3D 深度无效，也立即退出原地搜索，切回 NAV/RETURN，由 FAR_2D 接管。\n        # 这用于消除“已经识别到 ID2/ID0，但还多原地转一圈”的偶发现象。\n        try:\n            if self.state == State.REACQUIRE_TARGET and int(tag_id) == int(self.target_id):\n                if int(self.target_id) == int(self.home_id):\n                    return_state = State.RETURN_HOME\n                    self.return_start_time = time.time()\n                    self.has_seen_home_once = True\n                    self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                else:\n                    return_state = State.NAV_TO_TAG\n                    self.nav_start_time = time.time()\n                    # 这里不强行认为 3D 已稳定，只说明 2D 已看到；\n                    # 下一轮 NAV_TO_TAG 会优先走 FAR_2D_GUIDANCE。\n                    self.has_seen_target_once = False\n                    self.target_seen_count = 0\n\n                now2 = time.time()\n                self.state = return_state\n                self.reset_pulse_wait()\n                self.waiting_after_pulse = False\n                self.arrived_ok_count = 0\n                self.reacquire_start_time = None\n                self.reacquire_return_state = None\n                self.last_reacquire_cmd_time = 0.0\n                self.last_wait_log_time = 0.0\n                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n                self.last_far_2d_cmd_time = 0.0\n                self.reacquire_hit_stop_until = now2 + 0.30\n                self.publish_cmd('STOP')\n                self.get_logger().info(\n                    f'STEP21N: REACQUIRE_TARGET observe_only hit target_id={tag_id}. '\n                    f'STOP and return to {self.state.name}; FAR_2D will take over if 3D is invalid.'\n                )\n                return\n        except Exception:\n            pass\n\n"
DETECTIONS_REACQUIRE_EXIT = "\n        # Step21N：REACQUIRE_TARGET 中只要 /detections 看到当前目标 ID，\n        # 立即退出原地搜索，避免目标短暂入画后继续多转一圈。\n        try:\n            if self.state == State.REACQUIRE_TARGET and int(det_id) == int(self.target_id):\n                if int(self.target_id) == int(self.home_id):\n                    return_state = State.RETURN_HOME\n                    self.return_start_time = time.time()\n                    self.has_seen_home_once = True\n                    self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                else:\n                    return_state = State.NAV_TO_TAG\n                    self.nav_start_time = time.time()\n                    self.has_seen_target_once = False\n                    self.target_seen_count = 0\n\n                now2 = time.time()\n                self.state = return_state\n                self.reset_pulse_wait()\n                self.waiting_after_pulse = False\n                self.arrived_ok_count = 0\n                self.reacquire_start_time = None\n                self.reacquire_return_state = None\n                self.last_reacquire_cmd_time = 0.0\n                self.last_wait_log_time = 0.0\n                self.far_2d_hold_until = max(float(getattr(self, 'far_2d_hold_until', 0.0)), now2 + 2.20)\n                self.last_far_2d_cmd_time = 0.0\n                self.reacquire_hit_stop_until = now2 + 0.30\n                self.publish_cmd('STOP')\n                self.get_logger().info(\n                    f'STEP21N: REACQUIRE_TARGET detections2d hit target_id={det_id}. '\n                    f'STOP and return to {self.state.name}; u={float(u):.1f}, v={float(v):.1f}.'\n                )\n                return\n        except Exception:\n            pass\n\n"
STARTUP_OLD = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
STARTUP_NEW = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n        self.get_logger().warn('STEP21N ACTIVE: REACQUIRE exits on 2D/observe_only target hit.')\n"


def patch_target3d_callback(text: str) -> str:
    if "STEP21N: REACQUIRE_TARGET observe_only hit target_id" in text:
        print("[OK] target3d observe_only reacquire fast-exit already patched.")
        return text

    start = text.find("    def target3d_callback(self, msg: String):")
    if start < 0:
        raise RuntimeError("cannot find target3d_callback")

    # Insert after Step21J observe_only cache block if present, before valid check.
    anchor = "        # Step12: 即使 3D depth 无效，只要 AprilTag 2D 已进入 close docking visual gate，\n"
    pos = text.find(anchor, start)
    if pos >= 0:
        return text[:pos] + TARGET3D_OBSERVE_REACQUIRE_EXIT + text[pos:]

    # Fallback: insert after tag_id match check.
    anchor2 = "        if tag_id != int(self.target_id):\n            return\n\n"
    pos = text.find(anchor2, start)
    if pos < 0:
        raise RuntimeError("cannot find insertion point in target3d_callback")
    insert_pos = pos + len(anchor2)
    return text[:insert_pos] + TARGET3D_OBSERVE_REACQUIRE_EXIT + text[insert_pos:]


def patch_detections2d_callback(text: str) -> str:
    if "STEP21N: REACQUIRE_TARGET detections2d hit target_id" in text:
        print("[OK] detections2d reacquire fast-exit already patched.")
        return text

    start = text.find("    def detections2d_callback(self, msg: AprilTagDetectionArray):")
    if start < 0:
        raise RuntimeError("cannot find detections2d_callback")

    marker = "        self.last_detection2d_time = time.time()\n"
    pos = text.find(marker, start)
    if pos < 0:
        raise RuntimeError("cannot find last_detection2d_time assignment in detections2d_callback")

    insert_pos = pos + len(marker)
    return text[:insert_pos] + DETECTIONS_REACQUIRE_EXIT + text[insert_pos:]


def patch_startup_log(text: str) -> str:
    if "STEP21N ACTIVE" in text:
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
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21n_reacquire_2d_fast_exit_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    try:
        text = patch_target3d_callback(text)
        text = patch_detections2d_callback(text)
        text = patch_startup_log(text)

        TARGET.write_text(text, encoding="utf-8")
        py_compile.compile(str(TARGET), doraise=True)

    except Exception as exc:
        print(f"[ERROR] patch failed or syntax check failed: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(2)

    print("[OK] Step21N installed successfully.")
    print("[NEXT] restart:")
    print("  tmux kill-session -t target3d_test 2>/dev/null || true")
    print("  cd /home/sunrise/project/scripts && bash start_target3d_closed_loop_tmux.sh")


if __name__ == "__main__":
    main()
