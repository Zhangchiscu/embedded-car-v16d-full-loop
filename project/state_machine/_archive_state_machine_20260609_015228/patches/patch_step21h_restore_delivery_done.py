#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_step21h_restore_delivery_done.py

最小修复：恢复 UI “投递完成/开始返航 (/delivery_done)” 对 WAIT_CONFIRM → DELIVERY_DONE → SEARCH_HOME 的触发。
只增加 /delivery_done 订阅和 delivery_done_callback，不改 2D/3D 导航、不改避障、不改到达阈值。
"""

from pathlib import Path
import shutil
import time
import py_compile
import sys

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

CONFIRM_BLOCK = "        self.confirm_sub = self.create_subscription(\n            Bool,\n            '/confirm_btn',\n            self.confirm_callback,\n            10\n        )\n\n"
DELIVERY_SUB_BLOCK = "        self.confirm_sub = self.create_subscription(\n            Bool,\n            '/confirm_btn',\n            self.confirm_callback,\n            10\n        )\n\n        # Step21H：UI“投递完成/开始返航”按钮使用 /delivery_done。\n        # 这一路径必须与 /confirm_btn 等价，否则 WAIT_CONFIRM 后无法开始返航。\n        self.delivery_done_sub = self.create_subscription(\n            Bool,\n            '/delivery_done',\n            self.delivery_done_callback,\n            10\n        )\n\n"
CALLBACK_CODE = "    def delivery_done_callback(self, msg: Bool):\n        '''\n        Step21H：兼容 UI 的 /delivery_done 按钮。\n\n        当前 UI 左侧按钮“投递完成/开始返航”发布的是 /delivery_done。\n        状态机原本只响应 /confirm_btn，导致 WAIT_CONFIRM 后点击返航无效。\n        '''\n        if msg.data and self.state == State.WAIT_CONFIRM:\n            self.state = State.DELIVERY_DONE\n            self.reset_pulse_wait()\n            self.arrived_ok_count = 0\n            self.publish_cmd('STOP')\n            self.get_logger().info('Delivery_done received. STATE=DELIVERY_DONE')\n\n"


def main():
    if not TARGET.exists():
        print(f"[ERROR] target not found: {TARGET}")
        sys.exit(1)

    text = TARGET.read_text(encoding="utf-8")

    if "self.delivery_done_sub" in text and "def delivery_done_callback" in text:
        print("[OK] /delivery_done support already exists. No change.")
        return

    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = TARGET.with_name(f"main_state_target3d.py.bak_step21h_delivery_done_{ts}")
    shutil.copy2(TARGET, backup)
    print(f"[OK] backup saved: {backup}")

    if "self.delivery_done_sub" not in text:
        if CONFIRM_BLOCK not in text:
            print("[ERROR] cannot find confirm_sub block; rollback.")
            shutil.copy2(backup, TARGET)
            sys.exit(2)
        text = text.replace(CONFIRM_BLOCK, DELIVERY_SUB_BLOCK, 1)

    if "def delivery_done_callback" not in text:
        marker = "    def _detection_id_to_int(self, det):\n"
        if marker not in text:
            print("[ERROR] cannot find insertion point before _detection_id_to_int; rollback.")
            shutil.copy2(backup, TARGET)
            sys.exit(3)
        text = text.replace(marker, CALLBACK_CODE + marker, 1)

    TARGET.write_text(text, encoding="utf-8")

    try:
        py_compile.compile(str(TARGET), doraise=True)
    except Exception as exc:
        print(f"[ERROR] syntax check failed after patch: {exc}")
        print(f"[INFO] rollback to backup: {backup}")
        shutil.copy2(backup, TARGET)
        sys.exit(4)

    print("[OK] Step21H installed: /delivery_done now triggers WAIT_CONFIRM -> DELIVERY_DONE.")
    print("[NEXT] restart target3d_test.")


if __name__ == "__main__":
    main()
