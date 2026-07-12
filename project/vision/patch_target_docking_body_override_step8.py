#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_target_docking_body_override_step8.py

第八步：修复靠近 AprilTag 后仍被识别成障碍物的问题。

现象：
  /obstacle_brief:
    level=STOP
    C≈0.41m
    L≈0.79m
    R≈0.48m
    src=normal
    target_excl=True

原因：
  第七步要求 sides_clear_for_docking=True；
  但目标板/支架/底座会污染 right ROI，导致 R≈0.48m，
  sides_clear_for_docking=False，于是 STOP 没有被忽略。

修复：
  target_excl=True 且 target_z<=0.90m 且 center_near>=0.35m 时，
  将 WARN/STOP/UNKNOWN 视为目标本体，降级为 CLEAR。
  center_near<0.35m 仍保持 STOP，避免极近危险物被忽略。

只修改：
  /home/sunrise/project/vision/target_3d_monitor.py
"""

from pathlib import Path
import shutil
import time
import re

TARGET = Path("/home/sunrise/project/vision/target_3d_monitor.py")

NEW_CONDITIONAL_BLOCK = "            # 第八步：近距离目标对接强豁免。\n            # 实测显示：target_excl=True 时，AprilTag 板、支架、底座会同时污染 center/right ROI，\n            # 旧逻辑要求 left/right 全部 clear，导致 R≈0.48m 时仍然 STOP，无法进入 FINAL_ALIGN。\n            #\n            # 新逻辑：只要当前 active target 已进入近距离对接区，且中心距离不是极近危险值，\n            # 就把当前 WARN/STOP 视为目标本体，交还给原 AprilTag 对接逻辑。\n            #\n            # 安全底线：center_near < 0.35m 仍不忽略，继续 STOP。\n            center_not_extreme_danger = (\n                center_near is not None and\n                np.isfinite(center_near) and\n                center_near >= 0.35\n            )\n\n            target_body_override = bool(\n                close_target_docking and\n                center_not_extreme_danger and\n                level in ['WARN', 'STOP', 'UNKNOWN']\n            )\n\n            if target_body_override:\n                old_level = level\n                level = 'CLEAR'\n                has_obstacle = False\n                action_hint = f'TARGET_DOCKING_IGNORE_{old_level}_BODY'\n\n            elif self.obstacle_target_exclusion_ignore_warn and level == 'WARN' and sides_clear_for_docking:\n                level = 'CLEAR'\n                has_obstacle = False\n                action_hint = 'TARGET_DOCKING_IGNORE_WARN'\n\n            elif level == 'STOP' and close_target_docking and sides_clear_for_docking and center_not_too_close:\n                # 保留第七步原有逻辑作为次级兜底。\n                level = 'CLEAR'\n                has_obstacle = False\n                action_hint = 'TARGET_DOCKING_IGNORE_CENTER_STOP'\n\n            elif level == 'UNKNOWN':\n                level = 'CLEAR'\n                has_obstacle = False\n                action_hint = 'TARGET_DOCKING_IGNORE_UNKNOWN'\n"


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_docking_body_override_step8_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def patch_file(s: str) -> str:
    if "TARGET_DOCKING_IGNORE_STOP_BODY" in s or "target_body_override" in s:
        return s

    pattern = re.compile(
        r"            if self\.obstacle_target_exclusion_ignore_warn and level == 'WARN' and sides_clear_for_docking:\n"
        r"                level = 'CLEAR'\n"
        r"                has_obstacle = False\n"
        r"                action_hint = 'TARGET_DOCKING_IGNORE_WARN'\n\n"
        r"            elif level == 'STOP' and close_target_docking and sides_clear_for_docking and center_not_too_close:\n"
        r".*?"
        r"            elif level == 'UNKNOWN':\n"
        r"                level = 'CLEAR'\n"
        r"                has_obstacle = False\n"
        r"                action_hint = 'TARGET_DOCKING_IGNORE_UNKNOWN'\n",
        re.S
    )

    if not pattern.search(s):
        raise RuntimeError(
            "找不到第七步 target docking 条件块。请确认当前 target_3d_monitor.py 已经安装过第七步补丁；"
            "或把 grep -n \"TARGET_DOCKING_IGNORE\" target_3d_monitor.py 的结果发给我。"
        )

    return pattern.sub(NEW_CONDITIONAL_BLOCK, s, count=1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = patch_file(s)
    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 已写入第八步 target docking body override 修复")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 规则：target_excl=True 且 close docking 且 center_near>=0.35m 时，WARN/STOP/UNKNOWN 降级为 CLEAR")
    print("[OK] 请运行不写 pyc 的语法检查，或直接重启闭环")


if __name__ == "__main__":
    main()
