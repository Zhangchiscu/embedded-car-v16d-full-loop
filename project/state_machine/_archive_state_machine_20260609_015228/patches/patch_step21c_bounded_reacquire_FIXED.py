#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21c_bounded_reacquire_FIXED.py

修复上一版 Step21C 补丁的语法插入问题。
本版不会向 main_state_target3d.py 插入三引号 docstring，只插入普通注释。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys


TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
NEW_FUNC = '    def handle_avoid_reacquire_target(self):\n        # Step21C FIXED: bounded reacquire after fixed bypass.\n        # 1) Avoid infinite SEARCH_LEFT after bypass.\n        # 2) LEFT bypass searches RIGHT first; RIGHT bypass searches LEFT first.\n        # 3) OUT_OF_RANGE / DEPTH_INVALID / NaN target_3d must not count as success.\n        # 4) Timeout returns to NAV_TO_TAG waiting mode, not SAFE_STOP.\n        now = time.time()\n        self.publish_target3d_target_id(force=False)\n\n        if self.avoid_reacquire_start_time is None:\n            self.avoid_reacquire_start_time = now\n            self.avoid_last_reacquire_cmd_time = 0.0\n            self.avoid_reacquire_search_pulses = 0\n\n        if self.target3d_fresh() and self.current_target3d is not None:\n            try:\n                tid = int(self.current_target3d.get(\'id\', -999))\n                x = float(self.current_target3d.get(\'x\', float(\'nan\')))\n                z = float(self.current_target3d.get(\'z\', float(\'nan\')))\n                stage = str(self.current_target3d.get(\'distance_stage_by_z\', \'UNKNOWN\')).upper()\n                valid = bool(self.current_target3d.get(\'valid\', True))\n\n                geometry_ok = (\n                    tid == int(self.target_id)\n                    and valid\n                    and math.isfinite(x)\n                    and math.isfinite(z)\n                    and stage not in [\'DEPTH_INVALID\', \'OUT_OF_RANGE\', \'UNKNOWN\']\n                    and 0.20 <= z <= 3.20\n                    and abs(x) <= 1.20\n                )\n\n                if geometry_ok:\n                    self.state = State.NAV_TO_TAG\n                    self.has_seen_target_once = True\n                    self.target_seen_count = max(self.target_seen_count, self.min_seen_count)\n                    self.last_seen_time = now\n                    self.reset_pulse_wait()\n                    self.arrived_ok_count = 0\n                    self.publish_cmd(\'STOP\')\n                    self.get_logger().warn(\n                        f\'AVOID_REACQUIRE_TARGET success. X={x:.3f}m, Z={z:.3f}m, \'\n                        f\'stage={stage}. STATE=NAV_TO_TAG.\'\n                    )\n                    return\n\n                if tid == int(self.target_id):\n                    self.get_logger().info(\n                        f\'AVOID_REACQUIRE_TARGET sees tag but not usable yet: \'\n                        f\'X={x:.3f}, Z={z:.3f}, stage={stage}, valid={valid}. Continue bounded search.\'\n                    )\n            except Exception as exc:\n                self.get_logger().info(f\'AVOID_REACQUIRE_TARGET parse target3d failed: {exc}\')\n\n        elapsed = now - self.avoid_reacquire_start_time\n        max_pulses = 8\n        max_time = 10.0\n\n        if str(self.avoid_side).upper() == \'LEFT\':\n            search_cmd = \'SEARCH_RIGHT\'\n        else:\n            search_cmd = \'SEARCH_LEFT\'\n\n        if elapsed > max_time or getattr(self, \'avoid_reacquire_search_pulses\', 0) >= max_pulses:\n            self.publish_cmd(\'STOP\')\n            self.current_target3d = None\n            self.last_seen_time = None\n            self.has_seen_target_once = False\n            self.target_seen_count = 0\n            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.state = State.NAV_TO_TAG\n\n            self.get_logger().warn(\n                f\'AVOID_REACQUIRE_TARGET bounded search ended: \'\n                f\'pulses={getattr(self, "avoid_reacquire_search_pulses", 0)}/{max_pulses}, \'\n                f\'elapsed={elapsed:.1f}s. STOP and STATE=NAV_TO_TAG waiting target id={self.target_id}.\'\n            )\n            return\n\n        if now - self.avoid_last_reacquire_cmd_time >= self.bypass_reacquire_cmd_interval:\n            self.publish_cmd(search_cmd)\n            self.avoid_last_reacquire_cmd_time = now\n            self.avoid_reacquire_search_pulses = getattr(self, \'avoid_reacquire_search_pulses\', 0) + 1\n            self.get_logger().info(\n                f\'AVOID_REACQUIRE_TARGET: {search_cmd}, \'\n                f\'pulse={self.avoid_reacquire_search_pulses}/{max_pulses}, \'\n                f\'elapsed={elapsed:.1f}s. Waiting usable target id={self.target_id}.\'\n            )\n        else:\n            self.publish_cmd(\'STOP\')\n'
OLD_REACQUIRE_MARKER = '                self.avoid_reacquire_start_time = time.time()\n                self.avoid_last_reacquire_cmd_time = 0.0\n                self.state = State.AVOID_REACQUIRE_TARGET\n'
NEW_REACQUIRE_MARKER = '                self.avoid_reacquire_start_time = time.time()\n                self.avoid_last_reacquire_cmd_time = 0.0\n                self.avoid_reacquire_search_pulses = 0\n                self.state = State.AVOID_REACQUIRE_TARGET\n'


def replace_function(text: str, func_name: str, new_func: str) -> str:
    marker = f"    def {func_name}(self):"
    start = text.find(marker)
    if start < 0:
        raise RuntimeError(f"function not found: {func_name}")

    next_start = text.find("\n    def ", start + len(marker))
    if next_start < 0:
        raise RuntimeError(f"next function after {func_name} not found")

    return text[:start] + new_func.rstrip() + "\n\n" + text[next_start + 1:]


def ensure_import_math(text: str) -> str:
    if "\nimport math\n" in text or text.startswith("import math\n"):
        return text

    if "\nimport time\n" in text:
        return text.replace("\nimport time\n", "\nimport time\nimport math\n", 1)

    lines = text.splitlines(True)
    insert_at = 0
    for i, line in enumerate(lines[:20]):
        if line.startswith("import ") or line.startswith("from "):
            insert_at = i
            break
    lines.insert(insert_at, "import math\n")
    return "".join(lines)


def patch_text(text: str) -> str:
    if "Step21C FIXED: bounded reacquire after fixed bypass." in text:
        print("[OK] Step21C FIXED already installed.")
        return text

    text = ensure_import_math(text)
    text = replace_function(text, "handle_avoid_reacquire_target", NEW_FUNC)

    if OLD_REACQUIRE_MARKER in text:
        text = text.replace(OLD_REACQUIRE_MARKER, NEW_REACQUIRE_MARKER, 1)

    return text


def main():
    if not TARGET.exists():
        print(f"[ERROR] target file not found: {TARGET}")
        sys.exit(1)

    original = TARGET.read_text(encoding="utf-8")
    try:
        patched = patch_text(original)
    except Exception as exc:
        print(f"[ERROR] patch failed: {exc}")
        sys.exit(2)

    if patched == original:
        print("[OK] No change needed.")
        return

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21c_fixed_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    TARGET.write_text(patched, encoding="utf-8")

    try:
        py_compile.compile(str(TARGET), doraise=True)
    except Exception as exc:
        print(f"[ERROR] syntax check failed after patch: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(3)

    print("[OK] Step21C FIXED bounded reacquire patch installed.")
    print("[NEXT] restart target3d_test tmux session.")


if __name__ == "__main__":
    main()
