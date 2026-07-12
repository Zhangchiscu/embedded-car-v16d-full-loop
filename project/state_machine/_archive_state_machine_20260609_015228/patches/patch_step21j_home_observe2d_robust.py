#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21j_home_observe2d_robust.py

目的：
  修复返航阶段 SEARCH_HOME 明明已经从 /target_3d observe_only 看到 id=0，
  但因为 depth invalid / OUT_OF_RANGE，状态机一直 SEARCH_LEFT、不进入 RETURN_HOME 的问题。

修改原则：
  1. 不改去程 ID2 的 2D/3D 分段导航阈值；
  2. 不改固定宏动作避障参数；
  3. 不改底盘动作；
  4. 只补两处逻辑：
     - target3d_callback：只要 /target_3d 的 id 等于当前 target_id，就把 u/v 作为 2D 观测缓存；
     - SEARCH_HOME：只要 2D 看见 home id=0，就切入 RETURN_HOME，让 RETURN_HOME 后续用 FAR_2D/3D 决策。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

INSERT_AFTER_TAG_ID_CHECK = "\n        # Step21J：/target_3d observe_only 也可作为二维视觉观测。\n        # 关键点：这里必须放在 valid/depth 检查之前。\n        # 因为远距离或深度无效时，x/z 可能不可用，但 u/v 仍然能说明 AprilTag 已被二维相机看到。\n        now = time.time()\n        try:\n            obs_u = float(data.get('u', float('nan')))\n            obs_v = float(data.get('v', float('nan')))\n            obs_span = float(data.get('span_x', float('nan')))\n            if math.isfinite(obs_u) and math.isfinite(obs_v):\n                self.current_detection2d = {\n                    'id': int(tag_id),\n                    'u': obs_u,\n                    'v': obs_v,\n                    'decision_margin': float(data.get('decision_margin', 0.0)),\n                    'span_x': obs_span,\n                    'source': 'target_3d_observe_only',\n                }\n                self.last_detection2d_time = now\n        except Exception:\n            pass\n\n"
SEARCH_HOME_2D_BLOCK = '\n            # Step21J：SEARCH_HOME 阶段不能只等有效 3D。\n            # 只要二维已经看到 home id=0，就说明目标已经被相机扫到；\n            # 此时应进入 RETURN_HOME，由 RETURN_HOME 内部继续用 FAR_2D 或 3D 决策。\n            if self.detection2d_fresh():\n                self.publish_cmd(\'STOP\')\n                self.has_seen_home_once = True\n                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                self.return_start_time = time.time()\n                self.last_wait_log_time = 0.0\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.back_recover_steps = 0\n                self.state = State.RETURN_HOME\n                d = self.current_detection2d or {}\n                self.get_logger().info(\n                    \'STEP21J: Home id=0 visible in 2D/target_3d observe_only. \'\n                    f\'STATE=RETURN_HOME, u={float(d.get("u", float("nan"))):.1f}, \'\n                    f\'v={float(d.get("v", float("nan"))):.1f}.\'\n                )\n                return\n\n'


def patch_target3d_callback(text: str) -> str:
    if "Step21J：/target_3d observe_only 也可作为二维视觉观测" in text:
        print("[OK] target3d_callback observe_only 2D cache already patched.")
        return text

    start = text.find("    def target3d_callback(self, msg: String):")
    if start < 0:
        raise RuntimeError("cannot find def target3d_callback")

    anchor = "        if tag_id != int(self.target_id):\n            return\n\n"
    pos = text.find(anchor, start)
    if pos < 0:
        raise RuntimeError("cannot find tag_id check anchor inside target3d_callback")

    insert_pos = pos + len(anchor)
    return text[:insert_pos] + INSERT_AFTER_TAG_ID_CHECK + text[insert_pos:]


def patch_search_home(text: str) -> str:
    if "STEP21J: Home id=0 visible in 2D/target_3d observe_only" in text:
        print("[OK] SEARCH_HOME 2D-visible transition already patched.")
        return text

    start = text.find("        if self.state == State.SEARCH_HOME:")
    if start < 0:
        raise RuntimeError("cannot find SEARCH_HOME state block")

    anchor = "            self.publish_target3d_target_id(force=False)\n\n"
    pos = text.find(anchor, start)
    if pos < 0:
        raise RuntimeError("cannot find publish_target3d_target_id inside SEARCH_HOME")

    insert_pos = pos + len(anchor)
    return text[:insert_pos] + SEARCH_HOME_2D_BLOCK + text[insert_pos:]


def patch_startup_log(text: str) -> str:
    if "STEP21J ACTIVE" in text:
        return text

    old = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
    new = old + "        self.get_logger().warn('STEP21J ACTIVE: SEARCH_HOME accepts 2D/observe_only id=0 and enters RETURN_HOME.')\n"

    if old in text:
        return text.replace(old, new, 1)

    return text


def main():
    if not TARGET.exists():
        print(f"[ERROR] target file not found: {TARGET}")
        sys.exit(1)

    text = TARGET.read_text(encoding="utf-8")

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21j_home_observe2d_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    try:
        text = patch_target3d_callback(text)
        text = patch_search_home(text)
        text = patch_startup_log(text)

        TARGET.write_text(text, encoding="utf-8")
        py_compile.compile(str(TARGET), doraise=True)

    except Exception as exc:
        print(f"[ERROR] patch failed or syntax check failed: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(2)

    print("[OK] Step21J installed successfully.")
    print("[NEXT] restart target3d_test:")
    print("  tmux kill-session -t target3d_test 2>/dev/null || true")
    print("  cd /home/sunrise/project/scripts && bash start_target3d_closed_loop_tmux.sh")


if __name__ == "__main__":
    main()
