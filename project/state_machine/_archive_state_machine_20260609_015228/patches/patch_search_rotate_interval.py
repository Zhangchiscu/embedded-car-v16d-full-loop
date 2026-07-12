#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_search_rotate_interval.py

用途：
  延长小车原地旋转寻找 AprilTag 时，每次 SEARCH_LEFT/SEARCH_RIGHT 后的停顿观察间隔，
  让相机和 AprilTag 检测有更稳定的识别时间。

默认修改：
  self.search_cmd_interval = 1.60

如果当前 main_state_target3d.py 中存在以下参数，也会同步调整：
  self.reacquire_cmd_interval = 1.60
  self.initial_search_cmd_interval = 1.60
  self.far_2d_cmd_interval = 1.00

说明：
  - search_cmd_interval 主要影响 SEARCH_HOME / 原地搜索类逻辑。
  - reacquire_cmd_interval 如果存在，影响 REACQUIRE_TARGET 重新捕获目标时的旋转节奏。
  - far_2d_cmd_interval 如果存在，仅轻微放宽到 1.00s，避免二维远距离修正过密。
"""

from pathlib import Path
import re
import shutil
import time

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

SETTINGS = {
    "search_cmd_interval": "1.60",
    "reacquire_cmd_interval": "1.60",
    "initial_search_cmd_interval": "1.60",
    "far_2d_cmd_interval": "1.00",
}


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_search_interval_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def replace_assignment(text: str, name: str, value: str):
    pattern = rf"(self\.{re.escape(name)}\s*=\s*)([0-9.]+)"
    new_text, n = re.subn(pattern, rf"\g<1>{value}", text)
    return new_text, n


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)
    s = TARGET.read_text(encoding="utf-8")

    changed = []
    missing = []

    for name, value in SETTINGS.items():
        s2, n = replace_assignment(s, name, value)
        if n > 0:
            s = s2
            changed.append((name, value, n))
        else:
            missing.append(name)

    if not changed:
        raise SystemExit(
            "[ERROR] 没有找到可修改的搜索间隔参数。"
            "请检查 main_state_target3d.py 中是否存在 self.search_cmd_interval。"
        )

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 已延长原地旋转搜索间隔")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 修改项：")
    for name, value, n in changed:
        print(f"     self.{name} = {value}   ({n}处)")

    if missing:
        print("[INFO] 当前文件中不存在以下参数，已跳过：")
        for name in missing:
            print(f"       self.{name}")

    print("")
    print("[建议测试现象]")
    print("  SEARCH_LEFT / SEARCH_RIGHT 后，STOP 观察时间会变长，AprilTag 更容易稳定进入检测。")
    print("  如果仍然不稳定，可把 search_cmd_interval 继续调到 2.00。")
    print("  如果搜索变得太慢，可回调到 1.20。")


if __name__ == '__main__':
    main()
