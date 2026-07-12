#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_reacquire_hard_exit_step14.py

Step14：修复 REACQUIRE_TARGET 明明已经看到目标，却一直 SEARCH_LEFT 直到 timeout 的问题。

当前日志特征：
  target_3d_monitor:
    id=2, valid_ratio=1.00, Z≈0.8~1.7m
  main_state_target3d:
    [REACQUIRE_TARGET] cmd=SEARCH_LEFT. Scanning target_id=2 ...
    timeout > 120s

说明：
  视觉层已经识别到目标；
  状态机 REACQUIRE 分支没有及时退出。

补丁内容：
  1. 新增 try_exit_reacquire_if_target_seen();
  2. 在 State.REACQUIRE_TARGET 分支开头调用；
  3. 只要 /target_3d 新鲜、valid=true、id==当前 target_id，
     立即退出 REACQUIRE_TARGET，回到 reacquire_return_state。

只修改：
  /home/sunrise/project/state_machine/main_state_target3d.py
"""

from pathlib import Path
import shutil
import time

STATE = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
METHOD_CODE = '    def try_exit_reacquire_if_target_seen(self):\n        """\n        Step14: REACQUIRE_TARGET 硬兜底退出条件。\n\n        现象：\n          target_3d_monitor 已经持续输出 id=2 / id=0 且 valid=true，\n          但状态机仍停留在 REACQUIRE_TARGET，不断 SEARCH_LEFT，直到 timeout。\n\n        目的：\n          只要 /target_3d 新鲜、id 等于当前 self.target_id、valid=true，\n          就立即退出 REACQUIRE_TARGET，回到原 return_state。\n        """\n        if self.state != State.REACQUIRE_TARGET:\n            return False\n\n        if not self.target3d_fresh():\n            return False\n\n        t = self.current_target3d\n        if t is None:\n            return False\n\n        try:\n            tid = int(t.get(\'id\', -999))\n            valid = bool(t.get(\'valid\', False))\n        except Exception:\n            return False\n\n        if (not valid) or tid != int(self.target_id):\n            return False\n\n        # 根据目标 ID 选择默认返回状态。\n        # ID0 返航时，如果 reacquire_return_state 丢失，默认回 RETURN_HOME；\n        # ID2 任务时默认回 NAV_TO_TAG。\n        try:\n            if int(self.target_id) == 0 and hasattr(State, \'RETURN_HOME\'):\n                default_return_state = State.RETURN_HOME\n            else:\n                default_return_state = State.NAV_TO_TAG\n        except Exception:\n            default_return_state = State.NAV_TO_TAG\n\n        return_state = getattr(self, \'reacquire_return_state\', default_return_state)\n        if not isinstance(return_state, State):\n            return_state = default_return_state\n\n        self.state = return_state\n        self.reset_pulse_wait()\n        self.waiting_after_pulse = False\n        self.arrived_ok_count = 0\n\n        if hasattr(self, \'reacquire_start_time\'):\n            self.reacquire_start_time = None\n        if hasattr(self, \'last_reacquire_cmd_time\'):\n            self.last_reacquire_cmd_time = 0.0\n        if hasattr(self, \'reacquire_backoff_steps_done\'):\n            self.reacquire_backoff_steps_done = 0\n\n        # 先停一帧，避免上一条 SEARCH_LEFT/RIGHT 继续拖尾；\n        # 下一轮 loop 再由 NAV_TO_TAG / RETURN_HOME 正常决策。\n        self.publish_cmd(\'STOP\')\n\n        try:\n            x = float(t.get(\'x\', float(\'nan\')))\n            z = float(t.get(\'z\', float(\'nan\')))\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET HARD EXIT: found target_id={tid}, \'\n                f\'valid={valid}, X={x:.3f}, Z={z:.3f}. \'\n                f\'Return to {self.state.name}.\'\n            )\n        except Exception:\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET HARD EXIT: found target_id={tid}. \'\n                f\'Return to {self.state.name}.\'\n            )\n\n        return True\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_reacquire_hard_exit_step14_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def insert_method(s: str) -> str:
    if "def try_exit_reacquire_if_target_seen" in s:
        return s

    # 优先放在 loop 前，便于 REACQUIRE 分支调用。
    anchor = "    def loop(self):\n"
    if anchor not in s:
        raise RuntimeError("找不到 def loop(self)，无法插入 try_exit_reacquire_if_target_seen")
    return s.replace(anchor, METHOD_CODE + anchor, 1)


def patch_reacquire_branch(s: str) -> str:
    if "self.try_exit_reacquire_if_target_seen()" in s:
        return s

    lines = s.splitlines()
    for i, line in enumerate(lines):
        if line.startswith("        if self.state == State.REACQUIRE_TARGET:"):
            insert = [
                line,
                "            # Step14: 视觉层已经重新看到当前 target_id 时，立即退出 REACQUIRE。",
                "            if self.try_exit_reacquire_if_target_seen():",
                "                return",
            ]
            lines[i:i+1] = insert
            return "\n".join(lines) + "\n"

    raise RuntimeError("找不到 State.REACQUIRE_TARGET 分支")


def main():
    if not STATE.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {STATE}")

    backup = backup_file(STATE)

    s = STATE.read_text(encoding="utf-8")
    s = insert_method(s)
    s = patch_reacquire_branch(s)
    STATE.write_text(s, encoding="utf-8")

    print("[OK] Step14 REACQUIRE hard-exit 补丁已写入")
    print(f"[OK] backup: {backup}")
    print("[OK] 只要 /target_3d 新鲜、valid=true、id==target_id，就立即退出 REACQUIRE_TARGET")


if __name__ == "__main__":
    main()
