#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21m_search_home_callback_fast_exit.py

最小修复：
  SEARCH_HOME 阶段偶发“相机已经看见 ID0，但状态机仍然原地 SEARCH_LEFT”。

根因：
  Step21J 已经让 SEARCH_HOME 在 loop 中根据 detection2d_fresh() 切 RETURN_HOME。
  但如果 ID0 只在旋转过程中短暂进入画面，callback 收到这一帧后，
  下一轮 loop 前车体可能已经转走，detection2d_fresh 可能错过或被状态刷新影响。
  所以应在 callback 收到 home id=0 的瞬间直接抢占切 RETURN_HOME。

修改：
  1. target3d_callback 中，observe_only 看到 home id=0 时立即 RETURN_HOME；
  2. detections2d_callback 中，二维检测看到 home id=0 时立即 RETURN_HOME；
  3. 不改 ID2 去程、不改 FAR_2D 阈值、不改避障、不改底盘。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

TARGET3D_FAST_EXIT = "\n        # Step21M：SEARCH_HOME 中一旦 /target_3d observe_only 看到 home id=0，\n        # 立即切入 RETURN_HOME，不再等下一轮 loop 的 detection2d_fresh。\n        # 这是为了解决“短暂扫到 ID0，但下一轮 loop 前已经转走，导致仍然 SEARCH_HOME”的偶发现象。\n        try:\n            if self.state == State.SEARCH_HOME and int(tag_id) == int(self.home_id):\n                self.publish_cmd('STOP')\n                self.has_seen_home_once = True\n                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                self.return_start_time = time.time()\n                self.last_wait_log_time = 0.0\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.back_recover_steps = 0\n                self.reacquire_hit_stop_until = time.time() + 0.35\n                self.state = State.RETURN_HOME\n                self.get_logger().info(\n                    'STEP21M: SEARCH_HOME target3d_callback observe_only hit home id=0. '\n                    'STATE=RETURN_HOME immediately.'\n                )\n                return\n        except Exception:\n            pass\n\n"
DETECTIONS2D_FAST_EXIT = "\n        # Step21M：/detections 二维检测也可直接抢占 SEARCH_HOME。\n        # 如果二维检测短暂扫到 home id=0，立即进入 RETURN_HOME，避免错过这一帧。\n        try:\n            if self.state == State.SEARCH_HOME and int(det_id) == int(self.home_id):\n                self.publish_cmd('STOP')\n                self.has_seen_home_once = True\n                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                self.return_start_time = time.time()\n                self.last_wait_log_time = 0.0\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.back_recover_steps = 0\n                self.reacquire_hit_stop_until = time.time() + 0.35\n                self.state = State.RETURN_HOME\n                self.get_logger().info(\n                    f'STEP21M: SEARCH_HOME detections2d_callback hit home id=0. '\n                    f'STATE=RETURN_HOME immediately. u={float(u):.1f}, v={float(v):.1f}.'\n                )\n                return\n        except Exception:\n            pass\n\n"
SEARCH_HOME_GRACE = '\n            # Step21M：如果刚刚从 callback 抢占进入 RETURN_HOME，\n            # loop 可能还在同一周期走到这里；直接 return，避免继续发布 SEARCH。\n            if self.state != State.SEARCH_HOME:\n                return\n\n'

STARTUP_OLD = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
STARTUP_NEW = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n        self.get_logger().warn('STEP21M ACTIVE: SEARCH_HOME callback fast-exit to RETURN_HOME enabled.')\n"


def patch_target3d_callback(text: str) -> str:
    if "STEP21M: SEARCH_HOME target3d_callback observe_only hit home id=0" in text:
        print("[OK] target3d_callback fast exit already patched.")
        return text

    start = text.find("    def target3d_callback(self, msg: String):")
    if start < 0:
        raise RuntimeError("cannot find target3d_callback")

    # Insert after Step21J observe_only cache if present; otherwise after tag_id target check.
    anchor1 = "        # Step12: 即使 3D depth 无效，只要 AprilTag 2D 已进入 close docking visual gate，\n"
    pos = text.find(anchor1, start)
    if pos >= 0:
        return text[:pos] + TARGET3D_FAST_EXIT + text[pos:]

    anchor2 = "        if tag_id != int(self.target_id):\n            return\n\n"
    pos = text.find(anchor2, start)
    if pos < 0:
        raise RuntimeError("cannot find insertion point in target3d_callback")
    insert_pos = pos + len(anchor2)
    return text[:insert_pos] + TARGET3D_FAST_EXIT + text[insert_pos:]


def patch_detections2d_callback(text: str) -> str:
    if "STEP21M: SEARCH_HOME detections2d_callback hit home id=0" in text:
        print("[OK] detections2d_callback fast exit already patched.")
        return text

    # Insert after current_detection2d and last_detection2d_time assignment in detections2d_callback.
    anchor = """        self.current_detection2d = {
            'id': int(det_id),
            'u': float(u),
            'v': float(v),
            'decision_margin': float(margin),
        }
        self.last_detection2d_time = time.time()

"""
    if anchor in text:
        return text.replace(anchor, anchor + DETECTIONS2D_FAST_EXIT, 1)

    # More robust fallback: insert after "self.last_detection2d_time = time.time()" inside detections2d_callback.
    start = text.find("    def detections2d_callback(self, msg: AprilTagDetectionArray):")
    if start < 0:
        raise RuntimeError("cannot find detections2d_callback")
    marker = "        self.last_detection2d_time = time.time()\n"
    pos = text.find(marker, start)
    if pos < 0:
        raise RuntimeError("cannot find last_detection2d_time assignment in detections2d_callback")
    insert_pos = pos + len(marker)
    return text[:insert_pos] + DETECTIONS2D_FAST_EXIT + text[insert_pos:]


def patch_startup_log(text: str) -> str:
    if "STEP21M ACTIVE" in text:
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
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21m_home_callback_fast_exit_{ts}")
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

    print("[OK] Step21M installed successfully.")
    print("[NEXT] restart:")
    print("  tmux kill-session -t target3d_test 2>/dev/null || true")
    print("  cd /home/sunrise/project/scripts && bash start_target3d_closed_loop_tmux.sh")


if __name__ == "__main__":
    main()
