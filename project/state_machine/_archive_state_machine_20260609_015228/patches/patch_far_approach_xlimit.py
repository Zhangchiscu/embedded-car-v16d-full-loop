#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from pathlib import Path
import re, shutil, time

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

def backup_file(p):
    ts = time.strftime("%Y%m%d_%H%M%S")
    b = p.with_name(f"{p.stem}_backup_far_xlimit_{ts}{p.suffix}")
    shutil.copy2(p, b)
    return b

def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)
    s = TARGET.read_text(encoding="utf-8")

    # 1. 基础远/中距离前进阈值
    if "self.approach_forward_x_limit" not in s:
        anchor = "        self.search_x_limit = 1.00\n"
        insert = """        self.search_x_limit = 1.00

        # 远 / 中距离允许前进的横向阈值。
        # 注意：这不是最终到达验收阈值，只影响 APPROACH / BUFFER 阶段是否优先前进。
        # ARRIVED 最终停车仍然使用 arrived_x_limit = 0.05 m。
        self.approach_forward_x_limit = 0.30
        self.buffer_forward_x_limit = 0.15
"""
        if anchor not in s:
            raise SystemExit("[ERROR] 找不到 self.search_x_limit = 1.00 插入位置")
        s = s.replace(anchor, insert, 1)

    s = re.sub(r"self\.approach_forward_x_limit\s*=\s*[0-9.]+",
               "self.approach_forward_x_limit = 0.30", s, count=1)

    if "self.buffer_forward_x_limit" not in s:
        anchor = "        self.approach_forward_x_limit = 0.30\n"
        insert = """        self.approach_forward_x_limit = 0.30
        self.buffer_forward_x_limit = 0.15
"""
        if anchor not in s:
            raise SystemExit("[ERROR] 找不到 self.approach_forward_x_limit 插入 buffer 位置")
        s = s.replace(anchor, insert, 1)
    else:
        s = re.sub(r"self\.buffer_forward_x_limit\s*=\s*[0-9.]+",
                   "self.buffer_forward_x_limit = 0.15", s, count=1)

    # 2. 2m/3m 外更宽阈值
    if "self.approach_far2_forward_x_limit" not in s:
        anchor = "        self.approach_forward_x_limit = 0.30\n"
        insert = """        self.approach_forward_x_limit = 0.30
        # 更远距离时，允许更大的横向偏差先前进，提高接近效率。
        # Z > 2m: |X| <= 0.40m 允许前进
        # Z > 3m: |X| <= 0.50m 允许前进
        self.approach_far2_forward_x_limit = 0.40
        self.approach_far3_forward_x_limit = 0.50
"""
        if anchor not in s:
            raise SystemExit("[ERROR] 找不到 self.approach_forward_x_limit = 0.30 插入 far 阈值位置")
        s = s.replace(anchor, insert, 1)
    else:
        s = re.sub(r"self\.approach_far2_forward_x_limit\s*=\s*[0-9.]+",
                   "self.approach_far2_forward_x_limit = 0.40", s, count=1)
        s = re.sub(r"self\.approach_far3_forward_x_limit\s*=\s*[0-9.]+",
                   "self.approach_far3_forward_x_limit = 0.50", s, count=1)

    # 3. 行扫描替换 decide_nav_cmd_by_target3d 里的 APPROACH 分支
    lines = s.splitlines(keepends=True)
    starts = [i for i, line in enumerate(lines) if line.strip() == "if stage == 'APPROACH':"]
    if not starts:
        raise SystemExit("[ERROR] 找不到 if stage == 'APPROACH': 分支")
    start = starts[-1]

    end = None
    for j in range(start + 1, len(lines)):
        if lines[j].startswith("        return 'STOP', 'UNKNOWN'"):
            end = j
            break
    if end is None:
        raise SystemExit("[ERROR] 找不到 APPROACH 分支后的 return 'STOP', 'UNKNOWN'")

    new_block = [
        "        if stage == 'APPROACH':\n",
        "            # APPROACH 阶段按距离分段放宽横向前进阈值：\n",
        "            #   Z > 3.0m: |X| <= 0.50m 允许 FORWARD_STEP\n",
        "            #   Z > 2.0m: |X| <= 0.40m 允许 FORWARD_STEP\n",
        "            #   Z > 1.0m: |X| <= 0.30m 允许 FORWARD_STEP\n",
        "            if z > 3.0:\n",
        "                forward_x_limit = self.approach_far3_forward_x_limit\n",
        "                forward_phase = 'APPROACH_FORWARD_Z_GT_3M_X_0P50'\n",
        "            elif z > 2.0:\n",
        "                forward_x_limit = self.approach_far2_forward_x_limit\n",
        "                forward_phase = 'APPROACH_FORWARD_Z_GT_2M_X_0P40'\n",
        "            else:\n",
        "                forward_x_limit = self.approach_forward_x_limit\n",
        "                forward_phase = 'APPROACH_FORWARD_Z_GT_1M_X_0P30'\n",
        "\n",
        "            if ax <= forward_x_limit:\n",
        "                return 'FORWARD_STEP', forward_phase, False, False, False\n",
        "            if ax <= self.approach_x_limit:\n",
        "                return self.lateral_cmd_by_x(x), 'APPROACH_CORRECT_LATERAL', False, False, False\n",
        "            if ax <= self.search_x_limit:\n",
        "                return self.lateral_cmd_by_x(x), 'APPROACH_SEARCH_X', False, False, False\n",
        "            return 'STOP', 'APPROACH_BAD_X', False, False, True\n",
        "\n",
    ]

    lines = lines[:start] + new_block + lines[end:]
    TARGET.write_text("".join(lines), encoding="utf-8")

    print("[OK] 已修改 main_state_target3d.py")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] Z>3m: |X|<=0.50; Z>2m: |X|<=0.40; Z>1m: |X|<=0.30; BUFFER<=0.15")

if __name__ == "__main__":
    main()
