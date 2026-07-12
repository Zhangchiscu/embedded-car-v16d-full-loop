#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_state_machine_obstacle_hold_step4.py

第四步：状态机层增加 OBSTACLE_HOLD 粘滞停车逻辑。

运行：
  cd /home/sunrise/project/state_machine
  python3 patch_state_machine_obstacle_hold_step4.py
  python3 -m py_compile main_state_target3d.py
"""

from pathlib import Path
import shutil
import time
import re

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

NEW_OBSTACLE_METHODS = '    def obstacle_callback(self, msg: String):\n        """\n        接收视觉层发布的 /obstacle_state。\n\n        第四步：加入 obstacle hold 粘滞停车。\n        只要检测到一次 STOP，就至少保持 obstacle_hold_duration 秒 STOP。\n        这样可以抵抗深度 ROI 抖动和 topic 瞬时波动。\n        """\n        try:\n            data = json.loads(msg.data)\n        except Exception as exc:\n            self.get_logger().warn(f\'Failed to parse /obstacle_state JSON: {exc}\')\n            return\n\n        now = time.time()\n        self.current_obstacle_state = data\n        self.last_obstacle_time = now\n\n        level = str(data.get(\'level\', \'UNKNOWN\')).upper()\n        has_obstacle = bool(data.get(\'has_obstacle\', False))\n\n        if has_obstacle and level == \'STOP\':\n            # 关键：STOP 触发后保持一段时间，防止状态机在检测抖动间隙继续发前进/转向。\n            self.obstacle_hold_until = max(\n                self.obstacle_hold_until,\n                now + self.obstacle_hold_duration\n            )\n            self.obstacle_hold_active = True\n            self.obstacle_clear_stable_count = 0\n\n        elif level == \'CLEAR\' and not has_obstacle:\n            self.obstacle_clear_stable_count += 1\n        else:\n            self.obstacle_clear_stable_count = 0\n\n    def obstacle_state_fresh(self):\n        if self.current_obstacle_state is None:\n            return False\n        if self.last_obstacle_time is None:\n            return False\n        return (time.time() - self.last_obstacle_time) <= self.obstacle_state_timeout\n\n    def obstacle_stop_active(self):\n        """\n        第四步逻辑：\n          1. 当前新鲜 /obstacle_state 是 STOP：立即 active，并刷新 hold；\n          2. 即使当前 STOP 短暂消失，只要还在 hold 窗口内，也继续 active；\n          3. hold 超时后自动释放。\n\n        当前只响应 STOP，不响应 WARN。\n        WARN 前进拦截已由第三步底盘层负责。\n        """\n        now = time.time()\n\n        # 粘滞停车窗口：优先级最高。\n        if now < self.obstacle_hold_until:\n            self.obstacle_hold_active = True\n            return True\n\n        self.obstacle_hold_active = False\n\n        if not self.obstacle_state_fresh():\n            return False\n\n        obs = self.current_obstacle_state or {}\n        if obs.get(\'ok\', True) is False:\n            return False\n\n        level = str(obs.get(\'level\', \'UNKNOWN\')).upper()\n        has_obstacle = bool(obs.get(\'has_obstacle\', False))\n\n        if has_obstacle and level == \'STOP\':\n            self.obstacle_hold_until = max(\n                self.obstacle_hold_until,\n                now + self.obstacle_hold_duration\n            )\n            self.obstacle_hold_active = True\n            return True\n\n        return False\n\n    def obstacle_guard_motion_state(self):\n        """\n        只在运动相关状态下启用障碍物 STOP/HOLD。\n        """\n        return self.state in [\n            State.NAV_TO_TAG,\n            State.RETURN_HOME,\n            State.SEARCH_HOME,\n            State.BACK_TO_FINAL_ALIGN,\n            State.REACQUIRE_TARGET,\n        ]\n\n    def handle_obstacle_stop_only(self, context: str = \'\'):\n        """\n        状态机层全局 STOP/HOLD 保护。\n\n        第四步：一旦进入 obstacle hold，状态机本层不再继续发布\n        FORWARD_STEP / MICRO_LEFT / MICRO_RIGHT / SEARCH 等导航动作。\n        """\n        if not self.obstacle_stop_active():\n            return False\n\n        self.publish_cmd(\'STOP\')\n        self.arrived_ok_count = 0\n        self.waiting_after_pulse = False\n\n        now = time.time()\n        if now - self.last_obstacle_log_time >= 0.5:\n            obs = self.current_obstacle_state or {}\n            hold_left = max(0.0, self.obstacle_hold_until - now)\n            self.get_logger().warn(\n                f\'OBSTACLE HOLD {context}: \'\n                f\'level={obs.get("level", None)}, \'\n                f\'C={obs.get("center_near_m", None)}m, \'\n                f\'L={obs.get("left_near_m", None)}m, \'\n                f\'R={obs.get("right_near_m", None)}m, \'\n                f\'free_side={obs.get("free_side", "UNKNOWN")}, \'\n                f\'hold_left={hold_left:.2f}s. \'\n                f\'Publish /nav_cmd=STOP. No navigation command during hold.\'\n            )\n            self.last_obstacle_log_time = now\n\n        return True\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_obstacle_hold_step4_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_hold_vars(s: str) -> str:
    if "self.obstacle_hold_duration" in s and "self.obstacle_hold_until" in s:
        return s

    anchor = "        self.last_obstacle_log_time = 0.0\n"
    insert = anchor + """        # 第四步：obstacle STOP 粘滞停车。
        # 一次 STOP 触发后保持一段时间，防止视觉抖动期间状态机继续发前进/转向命令。
        self.obstacle_hold_duration = 2.00
        self.obstacle_hold_until = 0.0
        self.obstacle_hold_active = False
        self.obstacle_clear_stable_count = 0
"""
    if anchor not in s:
        raise RuntimeError("找不到 self.last_obstacle_log_time = 0.0 插入位置；请确认第二步补丁已安装")
    return s.replace(anchor, insert, 1)


def replace_obstacle_methods(s: str) -> str:
    pattern = re.compile(
        r"    def obstacle_callback\(self, msg: String\):\n.*?(?=    def target3d_callback\(self, msg: String\):)",
        re.S
    )
    if not pattern.search(s):
        raise RuntimeError("找不到 obstacle_callback 到 target3d_callback 的方法块；请确认第二步补丁已安装")
    return pattern.sub(NEW_OBSTACLE_METHODS, s, count=1)


def ensure_loop_guard(s: str) -> str:
    if "OBSTACLE GLOBAL STOP priority" not in s:
        raise RuntimeError("loop() 中未找到 OBSTACLE GLOBAL STOP priority；请先安装第二步状态机补丁")
    return s


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = ensure_hold_vars(s)
    s = replace_obstacle_methods(s)
    s = ensure_loop_guard(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 第四步状态机 OBSTACLE_HOLD 补丁已写入")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 当前逻辑：检测到 STOP 后，状态机至少保持 2.0s 持续 STOP，不再继续发导航动作")
    print("[OK] 第三步底盘前进拦截仍作为兜底保护")


if __name__ == "__main__":
    main()
