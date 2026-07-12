#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21i_home_2d_return.py

最小修复：SEARCH_HOME 阶段看到 id0 的二维/observe_only 后，立即切到 RETURN_HOME；
RETURN_HOME 中如果 3D 深度无效，则继续使用 FAR_2D_GUIDANCE 粗引导，直到 /target_3d 有效。

不改去程 ID2 分段阈值，不改固定避障参数，不改底盘。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

OLD_TARGET3D_BLOCK = "        # Step21D：只要 /target_3d 消息里 id 对，就说明二维 AprilTag 检测已看到目标。\n        # 即使深度无效 valid=false，也要记录 2D 可见，供 NAV_TO_TAG 决定“停止等待深度”。\n        now = time.time()\n        self.target2d_seen_time = now\n        self.target2d_seen_count += 1\n\n        valid = bool(data.get('valid', False))\n        if not valid:\n            return\n"
NEW_TARGET3D_BLOCK = "        # Step21I：只要 /target_3d 消息里 id 对，就说明二维 AprilTag 检测已看到目标。\n        # 即使深度无效 valid=false，也要记录 2D 可见。\n        # 同时从 target_3d_monitor 的 observe_only u/v 补充 current_detection2d，\n        # 这样 SEARCH_HOME / RETURN_HOME 也能在深度无效时用二维视觉粗引导。\n        now = time.time()\n        self.target2d_seen_time = now\n        self.target2d_seen_count += 1\n\n        try:\n            obs_u = float(data.get('u', float('nan')))\n            obs_v = float(data.get('v', float('nan')))\n            obs_span = float(data.get('span_x', float('nan')))\n            if math.isfinite(obs_u) and math.isfinite(obs_v):\n                self.current_detection2d = {\n                    'id': int(tag_id),\n                    'u': obs_u,\n                    'v': obs_v,\n                    'decision_margin': float(data.get('decision_margin', 0.0)),\n                    'span_x': obs_span,\n                    'source': 'target_3d_observe_only',\n                }\n                self.last_detection2d_time = now\n        except Exception:\n            pass\n\n        valid = bool(data.get('valid', False))\n        if not valid:\n            return\n"

OLD_RETURN_NO_FRESH = "        if not self.target3d_fresh():\n            if is_return:\n                if not self.has_seen_home_once:\n                    self.log_waiting('Waiting for home tag id=0 in /target_3d...')\n                    return\n\n                self.publish_cmd('STOP')\n                if self.tag_lost_too_long():\n                    self.state = State.SAFE_STOP\n                    self.reset_pulse_wait()\n                    self.arrived_ok_count = 0\n                    self.get_logger().warn('Home /target_3d lost too long in RETURN_HOME. STATE=SAFE_STOP')\n                return\n"
NEW_RETURN_NO_FRESH = "        if not self.target3d_fresh():\n            if is_return:\n                # Step21I：返航也必须支持“2D 可见但 3D 无效”的粗引导。\n                # 否则 SEARCH_HOME 能看到 id0，但 depth invalid 时会一直 SEARCH_LEFT，无法进入真正返航。\n                if self.handle_far_2d_guidance(State.RETURN_HOME):\n                    return\n\n                if not self.has_seen_home_once:\n                    self.log_waiting('Waiting for home tag id=0 in /target_3d or 2D FAR guidance...')\n                    return\n\n                self.publish_cmd('STOP')\n                if self.tag_lost_too_long():\n                    self.state = State.SAFE_STOP\n                    self.reset_pulse_wait()\n                    self.arrived_ok_count = 0\n                    self.get_logger().warn('Home /target_3d lost too long in RETURN_HOME. STATE=SAFE_STOP')\n                return\n"

OLD_SEARCH_HOME_START = '        if self.state == State.SEARCH_HOME:\n            now = time.time()\n            self.publish_target3d_target_id(force=False)\n\n            if self.has_seen_home_once:\n'
NEW_SEARCH_HOME_START = "        if self.state == State.SEARCH_HOME:\n            now = time.time()\n            self.publish_target3d_target_id(force=False)\n\n            # Step21I：SEARCH_HOME 阶段不能只等“有效 3D”。\n            # 只要二维已经看到 home id=0，就说明目标获取完成，应切到 RETURN_HOME。\n            # RETURN_HOME 内部再根据 2D/3D 可用性决定 FAR_2D 或 3D 导航。\n            if self.detection2d_fresh() or self.target2d_fresh():\n                self.publish_cmd('STOP')\n                self.return_start_time = time.time()\n                self.last_wait_log_time = 0.0\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.back_recover_steps = 0\n                self.has_seen_home_once = True\n                self.home_seen_count = max(self.home_seen_count, self.min_seen_count)\n                self.state = State.RETURN_HOME\n                self.get_logger().info(\n                    'Home id=0 visible in 2D/observe_only. '\n                    'STATE=RETURN_HOME. Use FAR_2D until usable /target_3d is available.'\n                )\n                return\n\n            if self.has_seen_home_once:\n"

STARTUP_OLD = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n"
STARTUP_NEW = "        self.get_logger().info('MainStateNode target3d version started. STATE=IDLE')\n        self.get_logger().warn('STEP21I ACTIVE: SEARCH_HOME 2D-visible -> RETURN_HOME + return FAR_2D enabled.')\n"


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if new.strip() in text:
        print(f"[OK] {label} already patched.")
        return text
    if old not in text:
        raise RuntimeError(f"anchor not found: {label}")
    return text.replace(old, new, 1)


def main():
    if not TARGET.exists():
        print(f"[ERROR] target file not found: {TARGET}")
        sys.exit(1)

    text = TARGET.read_text(encoding="utf-8")

    if "STEP21I ACTIVE" in text:
        print("[OK] Step21I already installed.")
        return

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21i_home_2d_return_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    try:
        text = replace_once(text, OLD_TARGET3D_BLOCK, NEW_TARGET3D_BLOCK, "target3d observe_only -> detection2d")
        text = replace_once(text, OLD_RETURN_NO_FRESH, NEW_RETURN_NO_FRESH, "RETURN_HOME far2d when no target3d")
        text = replace_once(text, OLD_SEARCH_HOME_START, NEW_SEARCH_HOME_START, "SEARCH_HOME 2D-visible -> RETURN_HOME")

        if STARTUP_OLD in text and "STEP21I ACTIVE" not in text:
            text = text.replace(STARTUP_OLD, STARTUP_NEW, 1)

        TARGET.write_text(text, encoding="utf-8")

        py_compile.compile(str(TARGET), doraise=True)

    except Exception as exc:
        print(f"[ERROR] patch failed or syntax check failed: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(2)

    print("[OK] Step21I installed.")
    print("[NEXT] restart target3d_test tmux session.")


if __name__ == "__main__":
    main()
