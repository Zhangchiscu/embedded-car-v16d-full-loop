#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21c_bounded_reacquire.py

Step21C 修复点：
1. AVOID_REACQUIRE_TARGET 不再无限 SEARCH_LEFT 旋转。
2. 左绕后优先 SEARCH_RIGHT，右绕后优先 SEARCH_LEFT。
3. 只在 /target_3d 几何有效时才判定 reacquire success。
4. 超过有限搜索脉冲后，STOP 并回到 NAV_TO_TAG 的“等待目标”状态，不直接 SAFE_STOP。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys


TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")


NEW_FUNC = r"""    def handle_avoid_reacquire_target(self):
        \"\"\"
        Step21C：固定绕障完成后的有限重捕获。

        原问题：
          - 固定宏动作完成后一直 SEARCH_LEFT；
          - 左绕后目标通常在车体右侧，继续 SEARCH_LEFT 会越扫越偏；
          - OUT_OF_RANGE / DEPTH_INVALID 也可能被误判为 reacquire success；
          - 最后在 NAV_TO_TAG 中 lost too long -> SAFE_STOP。

        新逻辑：
          - LEFT bypass 后 SEARCH_RIGHT；
          - RIGHT bypass 后 SEARCH_LEFT；
          - 只接受几何有效的 /target_3d；
          - 最多搜索有限次数，之后 STOP 并回到 NAV_TO_TAG 等待目标，不直接 SAFE_STOP。
        \"\"\"
        now = time.time()
        self.publish_target3d_target_id(force=False)

        if self.avoid_reacquire_start_time is None:
            self.avoid_reacquire_start_time = now
            self.avoid_last_reacquire_cmd_time = 0.0
            self.avoid_reacquire_search_pulses = 0

        # ===== 1. 严格判断 target_3d 是否真的可用于恢复导航 =====
        if self.target3d_fresh() and self.current_target3d is not None:
            try:
                tid = int(self.current_target3d.get('id', -999))
                x = float(self.current_target3d.get('x', float('nan')))
                z = float(self.current_target3d.get('z', float('nan')))
                stage = str(self.current_target3d.get('distance_stage_by_z', 'UNKNOWN')).upper()
                valid = bool(self.current_target3d.get('valid', True))

                geometry_ok = (
                    tid == int(self.target_id)
                    and valid
                    and math.isfinite(x)
                    and math.isfinite(z)
                    and stage not in ['DEPTH_INVALID', 'OUT_OF_RANGE', 'UNKNOWN']
                    and 0.20 <= z <= 3.20
                    and abs(x) <= 1.20
                )

                if geometry_ok:
                    self.state = State.NAV_TO_TAG
                    self.has_seen_target_once = True
                    self.target_seen_count = max(self.target_seen_count, self.min_seen_count)
                    self.last_seen_time = now
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.publish_cmd('STOP')
                    self.get_logger().warn(
                        f'AVOID_REACQUIRE_TARGET success. X={x:.3f}m, Z={z:.3f}m, '
                        f'stage={stage}. STATE=NAV_TO_TAG.'
                    )
                    return

                if tid == int(self.target_id):
                    self.get_logger().info(
                        f'AVOID_REACQUIRE_TARGET sees tag but not usable yet: '
                        f'X={x:.3f}, Z={z:.3f}, stage={stage}, valid={valid}. Continue bounded search.'
                    )
            except Exception as exc:
                self.get_logger().info(f'AVOID_REACQUIRE_TARGET parse target3d failed: {exc}')

        # ===== 2. 有限搜索，不允许一直转圈 =====
        elapsed = now - self.avoid_reacquire_start_time

        max_pulses = 8
        max_time = 10.0

        # 左绕后，车在原路径左侧，目标大概率在右侧，所以优先 SEARCH_RIGHT。
        # 右绕后反过来。
        if str(self.avoid_side).upper() == 'LEFT':
            search_cmd = 'SEARCH_RIGHT'
        else:
            search_cmd = 'SEARCH_LEFT'

        if elapsed > max_time or getattr(self, 'avoid_reacquire_search_pulses', 0) >= max_pulses:
            self.publish_cmd('STOP')

            # 不直接 SAFE_STOP。回到 NAV_TO_TAG 的“等待目标”状态。
            # 这样车不会继续转圈，也不会因为 lost_too_long 立刻死停。
            self.current_target3d = None
            self.last_seen_time = None
            self.has_seen_target_once = False
            self.target_seen_count = 0
            self.reset_pulse_wait()
            self.arrived_ok_count = 0
            self.state = State.NAV_TO_TAG

            self.get_logger().warn(
                f'AVOID_REACQUIRE_TARGET bounded search ended: '
                f'pulses={getattr(self, "avoid_reacquire_search_pulses", 0)}/{max_pulses}, '
                f'elapsed={elapsed:.1f}s. STOP and STATE=NAV_TO_TAG waiting target id={self.target_id}.'
            )
            return

        if now - self.avoid_last_reacquire_cmd_time >= self.bypass_reacquire_cmd_interval:
            self.publish_cmd(search_cmd)
            self.avoid_last_reacquire_cmd_time = now
            self.avoid_reacquire_search_pulses = getattr(self, 'avoid_reacquire_search_pulses', 0) + 1
            self.get_logger().info(
                f'AVOID_REACQUIRE_TARGET: {search_cmd}, '
                f'pulse={self.avoid_reacquire_search_pulses}/{max_pulses}, '
                f'elapsed={elapsed:.1f}s. Waiting usable target id={self.target_id}.'
            )
        else:
            self.publish_cmd('STOP')
"""


def replace_function(text: str, func_name: str, new_func: str) -> str:
    marker = f"    def {func_name}(self):"
    start = text.find(marker)
    if start < 0:
        raise RuntimeError(f"function not found: {func_name}")

    next_start = text.find("\n    def ", start + len(marker))
    if next_start < 0:
        raise RuntimeError(f"next function after {func_name} not found")

    return text[:start] + new_func.rstrip() + "\n\n" + text[next_start + 1:]


def patch_text(text: str) -> str:
    if "Step21C：固定绕障完成后的有限重捕获" in text:
        print("[OK] Step21C already installed.")
        return text

    text = replace_function(text, "handle_avoid_reacquire_target", NEW_FUNC)

    old = """\
                self.avoid_reacquire_start_time = time.time()
                self.avoid_last_reacquire_cmd_time = 0.0
                self.state = State.AVOID_REACQUIRE_TARGET
"""
    new = """\
                self.avoid_reacquire_start_time = time.time()
                self.avoid_last_reacquire_cmd_time = 0.0
                self.avoid_reacquire_search_pulses = 0
                self.state = State.AVOID_REACQUIRE_TARGET
"""
    if old in text:
        text = text.replace(old, new, 1)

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
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21c_{ts}")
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

    print("[OK] Step21C bounded reacquire patch installed.")
    print("[NEXT] restart target3d_test tmux session.")


if __name__ == "__main__":
    main()
