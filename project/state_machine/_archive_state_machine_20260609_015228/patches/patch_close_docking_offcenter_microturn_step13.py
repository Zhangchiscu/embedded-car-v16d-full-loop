#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_close_docking_offcenter_microturn_step13.py

Step13：修复 Step12 后“近距离 AprilTag 偏左/偏右只 STOP、不调整”的问题。

前提：
  已安装 Step12 close docking visual gate。

现象：
  状态机日志：
    DOCKING_VISUAL_GATE offcenter: state=DOCKING_CLOSE_OFFCENTER_RIGHT, u_error≈287px. STOP only
  小车停在 AprilTag 左右侧，不进入 WAIT_CONFIRM，也不修正。

修复：
  只修改 Step12 的 offcenter 分支：
    DOCKING_CLOSE_OFFCENTER_RIGHT -> MICRO_RIGHT
    DOCKING_CLOSE_OFFCENTER_LEFT  -> MICRO_LEFT
  并加 0.85s 冷却，避免高频左右抖动。

边界：
  - 不改 REACQUIRE_TARGET；
  - 不加后退；
  - 不影响 RETURN_HOME / SEARCH_HOME；
  - 只在 NAV_TO_TAG + close docking visual gate 生效。

运行：
  cd /home/sunrise/project/state_machine
  python3 patch_close_docking_offcenter_microturn_step13.py
"""

from pathlib import Path
import shutil
import time
import re

STATE = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
NEW_OFFCENTER_BLOCK = "        if dvs in ['DOCKING_CLOSE_OFFCENTER_LEFT', 'DOCKING_CLOSE_OFFCENTER_RIGHT']:\n            self.arrived_ok_count = 0\n\n            # Step13: close docking 近距离偏左/偏右时，做“低频微转修正”，而不是一直 STOP。\n            # 只在 docking_visual_gate 内生效，不影响远距离导航、RETURN_HOME、SEARCH_HOME。\n            #\n            # u_error > 0 / OFFCENTER_RIGHT：目标在画面右侧，先尝试 MICRO_RIGHT；\n            # u_error < 0 / OFFCENTER_LEFT ：目标在画面左侧，先尝试 MICRO_LEFT。\n            #\n            # 为避免左右抖动，这里加入冷却时间：\n            #   每隔 docking_visual_correction_interval 秒最多发一次微转；\n            #   两次微转之间只发 STOP，等待视觉更新。\n            now = time.time()\n            interval = float(getattr(self, 'docking_visual_correction_interval', 0.85))\n            last_t = float(getattr(self, 'last_docking_visual_correction_time', 0.0))\n\n            if dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':\n                cmd = 'MICRO_RIGHT'\n            else:\n                cmd = 'MICRO_LEFT'\n\n            if now - last_t >= interval:\n                self.publish_cmd(cmd)\n                self.last_docking_visual_correction_time = now\n                self.waiting_after_pulse = False\n                self.get_logger().warn(\n                    f'DOCKING_VISUAL_GATE offcenter correction: '\n                    f'state={dvs}, u_error={u_err:.1f}px, cmd={cmd}. '\n                    f'No REACQUIRE/backoff.'\n                )\n            else:\n                self.publish_cmd('STOP')\n                self.get_logger().warn(\n                    f'DOCKING_VISUAL_GATE offcenter wait: '\n                    f'state={dvs}, u_error={u_err:.1f}px, next correction in '\n                    f'{max(0.0, interval - (now - last_t)):.2f}s.'\n                )\n\n            return True\n"


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_close_docking_offcenter_microturn_step13_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_params(s: str) -> str:
    if "self.docking_visual_correction_interval" in s:
        return s

    # 插入到 Step12 或 wait_confirm 参数附近。
    anchors = [
        "        self.wait_confirm_x_limit = 0.10\n",
        "        self.wait_confirm_x_limit = 0.12\n",
        "        self.wait_confirm_z_upper_m = 0.40\n",
        "        self.arrived_confirm_frames = 3\n",
    ]

    insert = """        # Step13: 近距离 AprilTag 偏左/偏右时的低频微转修正。\n        self.docking_visual_correction_interval = 0.85\n        self.last_docking_visual_correction_time = 0.0\n"""

    for anchor in anchors:
        if anchor in s:
            return s.replace(anchor, anchor + insert, 1)

    # 找不到也没关系，运行时 getattr 有默认值；但为了记录，放到 __init__ 第一个 self 参数附近。
    fallback = "        self.current_target3d = None\n"
    if fallback in s:
        return s.replace(fallback, fallback + insert, 1)

    return s


def replace_offcenter_block(s: str) -> str:
    if "DOCKING_VISUAL_GATE offcenter correction" in s:
        return s

    # 精确替换 Step12 原始 block。
    old = """        if dvs in ['DOCKING_CLOSE_OFFCENTER_LEFT', 'DOCKING_CLOSE_OFFCENTER_RIGHT']:
            self.arrived_ok_count = 0
            self.publish_cmd('STOP')
            self.waiting_after_pulse = False
            self.get_logger().warn(
                f'DOCKING_VISUAL_GATE offcenter: state={dvs}, '
                f'u_error={u_err:.1f}px. STOP only; no REACQUIRE/backoff.'
            )
            return True
"""
    if old in s:
        return s.replace(old, NEW_OFFCENTER_BLOCK, 1)

    # 兼容行内容略有差异：从 if dvs in [...] 到 return True 整段替换。
    pattern = re.compile(
        r"        if dvs in \['DOCKING_CLOSE_OFFCENTER_LEFT', 'DOCKING_CLOSE_OFFCENTER_RIGHT'\]:\n"
        r".*?"
        r"            return True\n",
        re.S
    )

    matches = list(pattern.finditer(s))
    if not matches:
        raise RuntimeError(
            "找不到 Step12 offcenter STOP 分支。请确认已安装 Step12，或发送："
            "grep -n -A20 -B5 \"DOCKING_CLOSE_OFFCENTER\" main_state_target3d.py"
        )

    # 只替换第一个 offcenter 分支。
    m = matches[0]
    return s[:m.start()] + NEW_OFFCENTER_BLOCK + s[m.end():]


def main():
    if not STATE.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {STATE}")

    backup = backup_file(STATE)

    s = STATE.read_text(encoding="utf-8")
    s = ensure_params(s)
    s = replace_offcenter_block(s)
    STATE.write_text(s, encoding="utf-8")

    print("[OK] Step13 close docking offcenter micro-turn 补丁已写入")
    print(f"[OK] backup: {backup}")
    print("[OK] DOCKING_CLOSE_OFFCENTER_RIGHT -> MICRO_RIGHT")
    print("[OK] DOCKING_CLOSE_OFFCENTER_LEFT  -> MICRO_LEFT")
    print("[OK] 两次微转之间只 STOP，避免高频抖动")


if __name__ == "__main__":
    main()
