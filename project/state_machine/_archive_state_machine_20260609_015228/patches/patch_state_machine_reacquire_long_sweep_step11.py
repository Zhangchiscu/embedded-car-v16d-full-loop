#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_state_machine_reacquire_long_sweep_step11.py

Step11：修复 Step10 后 REACQUIRE_TARGET 左右摆动、无法稳定找回 AprilTag 的问题。

问题：
  Step10 的 REACQUIRE_TARGET_SMART 会按短周期左右切换：
    左几次 → 右几次 → 后退
  实车表现为“左右摆动”，不是完整扫描，容易一直找不到目标。

修复：
  1. 替换 handle_reacquire_target_smart；
  2. 改成“长扇区连续搜索”：
       优先方向连续 12 次
       反方向连续 16 次
       后退 2 次
       循环
  3. 搜索命令间隔改为 0.85s；
  4. 近距离丢目标仍然先 MICRO_BACKWARD 2 次。

只修改：
  /home/sunrise/project/state_machine/main_state_target3d.py
"""

from pathlib import Path
import shutil
import time
import re

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
NEW_METHOD = '    def handle_reacquire_target_smart(self):\n        """\n        Step11: 解决 Step10 后“左右摆动式搜索”的问题。\n\n        核心变化：\n          - 不再 3 次左、3 次右快速切换；\n          - 改为一个方向连续扫足够长时间，再反向扫；\n          - 近距离丢目标时先后退拉开视野；\n          - 未知位置丢目标时先做完整单向扫描，不马上来回摆。\n        """\n        now = time.time()\n        self.publish_target3d_target_id(force=False)\n\n        t = self.current_target3d\n\n        # 1. 重新看到目标：退出重捕获，回到原状态。\n        try:\n            if (\n                self.target3d_fresh()\n                and t is not None\n                and t.get(\'valid\', False)\n                and int(t.get(\'id\', -999)) == int(self.target_id)\n            ):\n                return_state = getattr(self, \'reacquire_return_state\', State.NAV_TO_TAG)\n                if not isinstance(return_state, State):\n                    return_state = State.NAV_TO_TAG\n\n                self.state = return_state\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.reacquire_start_time = None\n                self.last_reacquire_cmd_time = 0.0\n                self.reacquire_backoff_steps_done = 0\n                self.reacquire_sweep_index = 0\n\n                try:\n                    x = float(t.get(\'x\', float(\'nan\')))\n                    z = float(t.get(\'z\', float(\'nan\')))\n                    self.get_logger().info(\n                        f\'REACQUIRE_TARGET success id={t.get("id")}, \'\n                        f\'X={x:.3f}, Z={z:.3f}. Return to {self.state.name}\'\n                    )\n                except Exception:\n                    self.get_logger().info(f\'REACQUIRE_TARGET success. Return to {self.state.name}\')\n                return\n        except Exception as exc:\n            self.get_logger().warn(f\'REACQUIRE_TARGET fresh-check failed: {exc}\')\n\n        # 2. 初始化重捕获状态。\n        if getattr(self, \'reacquire_start_time\', None) is None:\n            self.reacquire_start_time = now\n            self.reacquire_backoff_steps_done = 0\n            self.reacquire_sweep_index = 0\n            self.last_reacquire_cmd_time = 0.0\n\n        elapsed = now - self.reacquire_start_time\n\n        timeout = getattr(self, \'reacquire_timeout\', 120.0)\n        if elapsed > timeout:\n            self.publish_cmd(\'STOP\')\n            self.state = State.SAFE_STOP\n            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.get_logger().warn(\n                f\'REACQUIRE_TARGET timeout > {timeout:.1f}s. STATE=SAFE_STOP\'\n            )\n            return\n\n        # Step11：搜索节奏比 Step10 稍快，但仍保留间隔给 AprilTag 检测。\n        interval = getattr(self, \'reacquire_sweep_cmd_interval\', 0.85)\n        if now - getattr(self, \'last_reacquire_cmd_time\', 0.0) < interval:\n            self.publish_cmd(\'STOP\')\n            return\n\n        # 3. 取最后一次目标位置；如果已经完全丢失，则 last_z=inf。\n        last_x = 0.0\n        last_z = float(\'inf\')\n        try:\n            if t is not None:\n                last_x = float(t.get(\'x\', 0.0))\n                last_z = float(t.get(\'z\', float(\'inf\')))\n        except Exception:\n            last_x = 0.0\n            last_z = float(\'inf\')\n\n        close_z = getattr(self, \'close_recovery_z\', 1.30)\n        close_lost = math.isfinite(last_z) and last_z <= close_z\n\n        # X > 0：目标最后在右侧，优先向右扫；X < 0：优先向左扫。\n        # 完全不知道方向时，默认先左扫一整段。\n        if last_x > 0.05:\n            prefer_cmd = \'SEARCH_RIGHT\'\n        elif last_x < -0.05:\n            prefer_cmd = \'SEARCH_LEFT\'\n        else:\n            prefer_cmd = \'SEARCH_LEFT\'\n\n        other_cmd = \'SEARCH_LEFT\' if prefer_cmd == \'SEARCH_RIGHT\' else \'SEARCH_RIGHT\'\n\n        # 4. 近距离丢目标：先后退，扩大视野。\n        done_backoff = getattr(self, \'reacquire_backoff_steps_done\', 0)\n        backoff_limit = getattr(self, \'reacquire_initial_backoff_steps\', 2)\n        if close_lost and done_backoff < backoff_limit:\n            cmd = \'MICRO_BACKWARD\'\n            self.reacquire_backoff_steps_done = done_backoff + 1\n            reason = \'close_lost_initial_backoff\'\n        else:\n            # 5. 连续大扇区搜索：不要左右摆动。\n            # 默认：一个方向连续 12 次，再反向 16 次，然后后退 2 次，循环。\n            prefer_steps = getattr(self, \'reacquire_prefer_sweep_steps\', 12)\n            reverse_steps = getattr(self, \'reacquire_reverse_sweep_steps\', 16)\n            back_steps = getattr(self, \'reacquire_periodic_backoff_steps\', 2)\n\n            seq = (\n                [prefer_cmd] * int(prefer_steps)\n                + [other_cmd] * int(reverse_steps)\n                + [\'MICRO_BACKWARD\'] * int(back_steps)\n            )\n\n            idx = getattr(self, \'reacquire_sweep_index\', 0)\n            cmd = seq[idx % len(seq)]\n            self.reacquire_sweep_index = idx + 1\n\n            if idx % len(seq) < prefer_steps:\n                reason = \'long_prefer_sweep\'\n            elif idx % len(seq) < prefer_steps + reverse_steps:\n                reason = \'long_reverse_sweep\'\n            else:\n                reason = \'sweep_backoff\'\n\n            if cmd == \'MICRO_BACKWARD\':\n                self.reacquire_backoff_steps_done = done_backoff + 1\n\n        self.publish_cmd(cmd)\n        self.last_reacquire_cmd_time = now\n\n        self.get_logger().info(\n            f\'[REACQUIRE_TARGET_SWEEP] cmd={cmd}, reason={reason}, \'\n            f\'elapsed={elapsed:.1f}s, last_x={last_x:.3f}, last_z={last_z:.3f}, \'\n            f\'sweep_idx={getattr(self, "reacquire_sweep_index", 0)}, \'\n            f\'backoff={getattr(self, "reacquire_backoff_steps_done", 0)}\'\n        )\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_reacquire_long_sweep_step11_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_params(s: str) -> str:
    # 允许重复执行，不重复插入
    if "self.reacquire_prefer_sweep_steps" in s:
        return s

    # 插在 Step10 参数之后
    anchors = [
        "        self.reacquire_initial_backoff_steps = 2\n",
        "        self.reacquire_backoff_steps_done = 0\n",
        "        self.last_reacquire_cmd_time = 0.0\n",
    ]
    for anchor in anchors:
        if anchor in s:
            insert = anchor + """        # Step11: 重捕获长扇区扫描，避免左右摆动。
        self.reacquire_sweep_cmd_interval = 0.85
        self.reacquire_prefer_sweep_steps = 12
        self.reacquire_reverse_sweep_steps = 16
        self.reacquire_periodic_backoff_steps = 2
        self.reacquire_sweep_index = 0
"""
            return s.replace(anchor, insert, 1)

    # 如果找不到 Step10 参数，就插在 target3d_timeout 后
    anchor = "        self.target3d_timeout = 0.8\n"
    if anchor in s:
        insert = anchor + """        # Step11: 重捕获长扇区扫描，避免左右摆动。
        self.reacquire_sweep_cmd_interval = 0.85
        self.reacquire_prefer_sweep_steps = 12
        self.reacquire_reverse_sweep_steps = 16
        self.reacquire_periodic_backoff_steps = 2
        self.reacquire_sweep_index = 0
"""
        return s.replace(anchor, insert, 1)

    raise RuntimeError("找不到参数插入位置")


def replace_smart_method(s: str) -> str:
    pattern = re.compile(
        r"    def handle_reacquire_target_smart\(self\):\n.*?(?=    def loop\(self\):)",
        re.S
    )
    if not pattern.search(s):
        raise RuntimeError("找不到 handle_reacquire_target_smart；请先确认 Step10 已安装")
    return pattern.sub(NEW_METHOD, s, count=1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = ensure_params(s)
    s = replace_smart_method(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] Step11 REACQUIRE long-sweep 补丁已写入")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] REACQUIRE_TARGET 现在会长时间单向搜索，再反向，不再左右摆动")


if __name__ == "__main__":
    main()
