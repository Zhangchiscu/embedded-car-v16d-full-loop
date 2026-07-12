#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_state_machine_close_lost_recovery_step10.py

Step10：解决“近距离横向偏差大 / 目标丢失后原地死转”的问题。

修改内容：
  1. APPROACH_BAD_X 不再 STOP，而是按 X 方向 SEARCH_LEFT/RIGHT 修正；
  2. 近距离且 |X| 过大时，先 MICRO_BACKWARD 拉开视野；
  3. REACQUIRE_TARGET 不再长期单方向 SEARCH_LEFT，改为：
       近距离先后退 → 优先方向搜索 → 反方向搜索 → 周期性后退；
  4. REACQUIRE_TARGET 阶段跳过 obstacle hold，避免重捕获动作被 STOP 卡住。
     底盘层仍会拦截前进类命令，安全兜底保留。

运行：
  cd /home/sunrise/project/state_machine
  python3 patch_state_machine_close_lost_recovery_step10.py

语法检查：
  python3 - <<'PY'
src=open("main_state_target3d.py","r",encoding="utf-8").read()
compile(src,"main_state_target3d.py","exec")
print("[OK] syntax check passed")
PY
"""

from pathlib import Path
import shutil
import time
import re

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

SMART_METHOD = '    def handle_reacquire_target_smart(self):\n        """\n        Step10: 近距离丢目标 / 横向偏差过大后的重捕获策略。\n\n        旧逻辑的问题：\n          REACQUIRE_TARGET 中长期单方向 SEARCH_LEFT，近距离时容易越转越偏，\n          AprilTag 反而更容易出视野。\n\n        新逻辑：\n          1. 如果已经重新看到当前 target_id，立即回到原 return_state；\n          2. 如果上一次看到目标时 Z 比较近，先 MICRO_BACKWARD 2 次拉开视野；\n          3. 后续不再单方向死转，而是按“优先方向 → 反方向 → 后退”的节奏循环；\n          4. SEARCH / BACKWARD 都不是前进类命令，不会绕开底盘前进拦截。\n        """\n        now = time.time()\n        self.publish_target3d_target_id(force=False)\n\n        t = self.current_target3d\n\n        # 已重新看到目标：返回原导航状态。\n        try:\n            if (\n                self.target3d_fresh()\n                and t is not None\n                and t.get(\'valid\', False)\n                and int(t.get(\'id\', -999)) == int(self.target_id)\n            ):\n                return_state = getattr(self, \'reacquire_return_state\', State.NAV_TO_TAG)\n                if not isinstance(return_state, State):\n                    return_state = State.NAV_TO_TAG\n\n                self.state = return_state\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.reacquire_start_time = None\n                self.last_reacquire_cmd_time = 0.0\n                self.reacquire_backoff_steps_done = 0\n\n                try:\n                    x = float(t.get(\'x\', float(\'nan\')))\n                    z = float(t.get(\'z\', float(\'nan\')))\n                    self.get_logger().info(\n                        f\'REACQUIRE_TARGET success id={t.get("id")}, \'\n                        f\'X={x:.3f}, Z={z:.3f}. Return to {self.state.name}\'\n                    )\n                except Exception:\n                    self.get_logger().info(f\'REACQUIRE_TARGET success. Return to {self.state.name}\')\n                return\n        except Exception as exc:\n            self.get_logger().warn(f\'REACQUIRE_TARGET fresh-check failed: {exc}\')\n\n        if getattr(self, \'reacquire_start_time\', None) is None:\n            self.reacquire_start_time = now\n            self.reacquire_backoff_steps_done = 0\n            self.last_reacquire_cmd_time = 0.0\n\n        elapsed = now - self.reacquire_start_time\n\n        timeout = getattr(self, \'reacquire_timeout\', 120.0)\n        if elapsed > timeout:\n            self.publish_cmd(\'STOP\')\n            self.state = State.SAFE_STOP\n            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.get_logger().warn(\n                f\'REACQUIRE_TARGET timeout > {timeout:.1f}s. STATE=SAFE_STOP\'\n            )\n            return\n\n        interval = getattr(self, \'reacquire_cmd_interval\', 1.60)\n        if now - getattr(self, \'last_reacquire_cmd_time\', 0.0) < interval:\n            self.publish_cmd(\'STOP\')\n            return\n\n        last_x = 0.0\n        last_z = float(\'inf\')\n        try:\n            if t is not None:\n                last_x = float(t.get(\'x\', 0.0))\n                last_z = float(t.get(\'z\', float(\'inf\')))\n        except Exception:\n            last_x = 0.0\n            last_z = float(\'inf\')\n\n        close_z = getattr(self, \'close_recovery_z\', 1.30)\n        close_lost = math.isfinite(last_z) and last_z <= close_z\n\n        # 根据最后一次 X 方向选择优先搜索方向。\n        # X > 0：目标在右侧，优先 SEARCH_RIGHT；X < 0：优先 SEARCH_LEFT。\n        prefer_cmd = \'SEARCH_RIGHT\' if last_x > 0 else \'SEARCH_LEFT\'\n        other_cmd = \'SEARCH_LEFT\' if prefer_cmd == \'SEARCH_RIGHT\' else \'SEARCH_RIGHT\'\n\n        done_backoff = getattr(self, \'reacquire_backoff_steps_done\', 0)\n        backoff_limit = getattr(self, \'reacquire_initial_backoff_steps\', 2)\n\n        if close_lost and done_backoff < backoff_limit:\n            cmd = \'MICRO_BACKWARD\'\n            self.reacquire_backoff_steps_done = done_backoff + 1\n            reason = \'close_lost_initial_backoff\'\n        else:\n            # 三段循环：优先方向搜索、反方向搜索、少量后退扩视野。\n            cycle = int(elapsed // max(interval, 0.1)) % 8\n            if cycle in [0, 1, 2]:\n                cmd = prefer_cmd\n                reason = \'prefer_search\'\n            elif cycle in [3, 4, 5]:\n                cmd = other_cmd\n                reason = \'reverse_search\'\n            else:\n                cmd = \'MICRO_BACKWARD\'\n                self.reacquire_backoff_steps_done = done_backoff + 1\n                reason = \'periodic_backoff\'\n\n        self.publish_cmd(cmd)\n        self.last_reacquire_cmd_time = now\n        self.get_logger().info(\n            f\'[REACQUIRE_TARGET_SMART] cmd={cmd}, reason={reason}, \'\n            f\'elapsed={elapsed:.1f}s, last_x={last_x:.3f}, last_z={last_z:.3f}, \'\n            f\'backoff={getattr(self, "reacquire_backoff_steps_done", 0)}\'\n        )\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_close_lost_recovery_step10_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_close_recovery_params(s: str) -> str:
    if "self.close_recovery_z" in s and "self.reacquire_initial_backoff_steps" in s:
        return s

    anchors = [
        "        self.search_cmd = 'SEARCH_LEFT'\n",
        "        self.search_cmd_interval = 0.8\n",
        "        self.target3d_timeout = 0.8\n",
    ]
    for anchor in anchors:
        if anchor in s:
            insert = anchor + """        # Step10: close-side / close-lost recovery 参数。
        self.close_recovery_z = 1.30
        self.close_recovery_x = 0.18
        self.reacquire_initial_backoff_steps = 2
        self.reacquire_backoff_steps_done = 0
        self.last_reacquire_cmd_time = 0.0
"""
            return s.replace(anchor, insert, 1)

    raise RuntimeError("找不到参数插入位置")


def patch_approach_bad_x(s: str) -> str:
    if "APPROACH_TURN_FOR_BAD_X_RIGHT" in s and "APPROACH_TURN_FOR_BAD_X_LEFT" in s:
        return s

    lines = s.splitlines()
    for i, line in enumerate(lines):
        if "return 'STOP', 'APPROACH_BAD_X'" in line or 'return "STOP", "APPROACH_BAD_X"' in line:
            indent = line[:len(line) - len(line.lstrip())]
            lines[i:i+1] = [
                indent + "if x > 0:",
                indent + "    return 'SEARCH_RIGHT', 'APPROACH_TURN_FOR_BAD_X_RIGHT', False, False, False",
                indent + "else:",
                indent + "    return 'SEARCH_LEFT', 'APPROACH_TURN_FOR_BAD_X_LEFT', False, False, False",
            ]
            return "\n".join(lines) + "\n"

    raise RuntimeError("找不到 APPROACH_BAD_X 的 STOP 返回语句")


def patch_close_side_visible_backoff(s: str) -> str:
    if "CLOSE_SIDE_BACKOFF_RIGHT" in s and "CLOSE_SIDE_BACKOFF_LEFT" in s:
        return s

    old = """        if t.get('arrived_xy_ok', False):
            return 'STOP', 'ARRIVED_CANDIDATE', True, False, False

        if stage == 'TOO_CLOSE':
"""
    new = """        if t.get('arrived_xy_ok', False):
            return 'STOP', 'ARRIVED_CANDIDATE', True, False, False

        # Step10: 近距离横向偏差过大时，不要继续原地转圈。
        # 先后退拉开视野，再交回普通导航修正。
        if z <= getattr(self, 'close_recovery_z', 1.30) and ax >= getattr(self, 'close_recovery_x', 0.18):
            if x > 0:
                return 'MICRO_BACKWARD', 'CLOSE_SIDE_BACKOFF_RIGHT', False, False, False
            else:
                return 'MICRO_BACKWARD', 'CLOSE_SIDE_BACKOFF_LEFT', False, False, False

        if stage == 'TOO_CLOSE':
"""
    if old not in s:
        raise RuntimeError("找不到 arrived_xy_ok 后的插入位置")
    return s.replace(old, new, 1)


def ensure_smart_method(s: str) -> str:
    if "def handle_reacquire_target_smart" in s:
        return s

    anchor = "    def loop(self):\n"
    if anchor not in s:
        raise RuntimeError("找不到 def loop(self)，无法插入 handle_reacquire_target_smart")
    return s.replace(anchor, SMART_METHOD + anchor, 1)


def replace_reacquire_branch(s: str) -> str:
    if "self.handle_reacquire_target_smart()" in s:
        return s

    lines = s.splitlines()
    start = None
    for i, line in enumerate(lines):
        if line.startswith("        if self.state == State.REACQUIRE_TARGET:"):
            start = i
            break

    if start is None:
        raise RuntimeError("找不到 loop() 中的 State.REACQUIRE_TARGET 分支")

    end = None
    for j in range(start + 1, len(lines)):
        line = lines[j]
        if line.startswith("        if self.state == State.") and "State.REACQUIRE_TARGET" not in line:
            end = j
            break

    if end is None:
        raise RuntimeError("找不到 REACQUIRE_TARGET 分支结束位置")

    replacement = [
        "        if self.state == State.REACQUIRE_TARGET:",
        "            self.handle_reacquire_target_smart()",
        "            return",
        "",
    ]
    lines[start:end] = replacement
    return "\n".join(lines) + "\n"


def patch_obstacle_hold_bypass_reacquire(s: str) -> str:
    if "REACQUIRE_TARGET 阶段也必须允许重捕获动作" in s:
        return s

    # 如果已有 SEARCH_HOME bypass，把它扩展为 SEARCH_HOME 或 REACQUIRE_TARGET。
    old = """        # 返航搜索 ID0 时必须允许原地旋转搜索，不能被 obstacle hold 卡住。
        if self.state == State.SEARCH_HOME:
            return False

"""
    new = """        # 返航搜索 ID0 时必须允许原地旋转搜索，不能被 obstacle hold 卡住。
        # REACQUIRE_TARGET 阶段也必须允许重捕获动作：SEARCH_LEFT/RIGHT 与 MICRO_BACKWARD。
        if self.state in [State.SEARCH_HOME, State.REACQUIRE_TARGET]:
            return False

"""
    if old in s:
        return s.replace(old, new, 1)

    # 没有 SEARCH_HOME bypass，则插入到 handle_obstacle_stop_only 开头。
    needle = "    def handle_obstacle_stop_only(self, context: str = ''):\n"
    idx = s.find(needle)
    if idx == -1:
        # 没有 obstacle hold 函数就不用处理
        return s

    func_start = idx + len(needle)
    insert = """        # REACQUIRE_TARGET 阶段也必须允许重捕获动作：SEARCH_LEFT/RIGHT 与 MICRO_BACKWARD。
        if self.state == State.REACQUIRE_TARGET:
            return False

"""
    return s[:func_start] + insert + s[func_start:]


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = ensure_close_recovery_params(s)
    s = patch_approach_bad_x(s)
    s = patch_close_side_visible_backoff(s)
    s = ensure_smart_method(s)
    s = replace_reacquire_branch(s)
    s = patch_obstacle_hold_bypass_reacquire(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] Step10 close-lost / close-side recovery 补丁已写入")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 近距离大横向偏差：先 MICRO_BACKWARD 拉开视野")
    print("[OK] REACQUIRE_TARGET：先后退、再左右交替搜索，不再单方向死转")


if __name__ == "__main__":
    main()
