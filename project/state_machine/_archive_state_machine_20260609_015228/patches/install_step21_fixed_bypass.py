#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
install_step21_fixed_bypass.py

安装 Step21 固定宏动作避障版 main_state_target3d.py。

用法：
  1. 把 main_state_target3d_step21_fixed_bypass.py 和本脚本放到：
       /home/sunrise/project/state_machine/
  2. 运行：
       cd /home/sunrise/project/state_machine
       python3 install_step21_fixed_bypass.py

安装动作：
  - 语法检查 patched 文件
  - 备份当前 main_state_target3d.py
  - 替换 main_state_target3d.py
  - 再次语法检查替换后的文件
"""

from pathlib import Path
import py_compile
import shutil
import time
import sys


def main():
    workdir = Path(__file__).resolve().parent
    patched = workdir / "main_state_target3d_step21_fixed_bypass.py"
    target = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

    if not patched.exists():
        print(f"[ERROR] 找不到 patched 文件: {patched}")
        sys.exit(1)

    if not target.exists():
        print(f"[ERROR] 找不到目标文件: {target}")
        sys.exit(1)

    print(f"[INFO] patched = {patched}")
    print(f"[INFO] target  = {target}")

    try:
        py_compile.compile(str(patched), doraise=True)
    except Exception as exc:
        print(f"[ERROR] patched 文件语法检查失败: {exc}")
        sys.exit(2)

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = target.with_name(f"main_state_target3d.py.bak_step21_{ts}")
    shutil.copy2(target, backup)
    print(f"[OK] 已备份当前文件到: {backup}")

    shutil.copy2(patched, target)

    try:
        py_compile.compile(str(target), doraise=True)
    except Exception as exc:
        print(f"[ERROR] 替换后的 main_state_target3d.py 语法检查失败: {exc}")
        print(f"[INFO] 自动回滚到备份: {backup}")
        shutil.copy2(backup, target)
        sys.exit(3)

    print("[OK] Step21 固定宏动作避障版状态机安装完成。")
    print("[NEXT] 重启 target3d_test tmux 后测试。")


if __name__ == "__main__":
    main()
