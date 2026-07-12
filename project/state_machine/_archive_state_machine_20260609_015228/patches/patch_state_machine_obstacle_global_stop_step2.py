#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_state_machine_obstacle_global_stop_step2.py

第二步：状态机层接入 /obstacle_state 的全局 STOP 保护。

作用：
  - 只修改 /home/sunrise/project/state_machine/main_state_target3d.py
  - 不修改视觉层
  - 不修改底盘控制层
  - 不做绕障
  - 只要 /obstacle_state 新鲜且 level=STOP、has_obstacle=true，
    状态机在运动相关状态下发布 /nav_cmd=STOP，并暂停当前导航动作。

运行：
  cd /home/sunrise/project/state_machine
  python3 patch_state_machine_obstacle_global_stop_step2.py
  python3 -m py_compile main_state_target3d.py
"""

from pathlib import Path
import shutil
import time
import re

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")


OBSTACLE_METHODS = """    def obstacle_callback(self, msg: String):
        \"""
        接收视觉层发布的 /obstacle_state。

        当前第二步只做全局 STOP，不做绕障。
        预期来源：
            target_3d_monitor_obstacle_light.py
        \"""
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse /obstacle_state JSON: {exc}')
            return

        self.current_obstacle_state = data
        self.last_obstacle_time = time.time()

    def obstacle_state_fresh(self):
        if self.current_obstacle_state is None:
            return False
        if self.last_obstacle_time is None:
            return False
        return (time.time() - self.last_obstacle_time) <= self.obstacle_state_timeout

    def obstacle_stop_active(self):
        \"""
        第二步只响应 STOP，不响应 WARN。

        WARN 阶段先只观察，避免误触发影响 AprilTag 闭环；
        等 STOP 停车稳定后，第三步再做“WARN 禁止前进”或底盘前进拦截。
        \"""
        if not self.obstacle_state_fresh():
            return False

        obs = self.current_obstacle_state or {}
        if obs.get('ok', True) is False:
            return False

        level = str(obs.get('level', 'UNKNOWN')).upper()
        has_obstacle = bool(obs.get('has_obstacle', False))

        return has_obstacle and level == 'STOP'

    def obstacle_guard_motion_state(self):
        \"""
        只在运动相关状态下启用障碍物 STOP。

        IDLE / WAIT_CONFIRM / DELIVERY_DONE / SAFE_STOP 本身就在 STOP，
        不需要额外处理。
        \"""
        return self.state in [
            State.NAV_TO_TAG,
            State.RETURN_HOME,
            State.SEARCH_HOME,
            State.BACK_TO_FINAL_ALIGN,
            State.REACQUIRE_TARGET,
        ]

    def handle_obstacle_stop_only(self, context: str = ''):
        \"""
        状态机层全局 STOP 保护。

        注意：
          这里仍然只是状态机层 STOP；
          如果底盘正在执行一个阻塞式 FORWARD_STEP，可能不能立即打断。
          底盘硬拦截放到第三步再做。
        \"""
        if not self.obstacle_stop_active():
            return False

        self.publish_cmd('STOP')
        self.arrived_ok_count = 0
        self.waiting_after_pulse = False

        now = time.time()
        if now - self.last_obstacle_log_time >= 1.0:
            obs = self.current_obstacle_state or {}
            self.get_logger().warn(
                f'OBSTACLE GLOBAL STOP {context}: '
                f'level={obs.get("level", None)}, '
                f'C={obs.get("center_near_m", None)}m, '
                f'L={obs.get("left_near_m", None)}m, '
                f'R={obs.get("right_near_m", None)}m, '
                f'free_side={obs.get("free_side", "UNKNOWN")}, '
                f'action_hint={obs.get("action_hint", obs.get("recommended_cmd", "NONE"))}. '
                f'Publish /nav_cmd=STOP. No avoidance yet.'
            )
            self.last_obstacle_log_time = now

        return True

"""


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_obstacle_global_stop_step2_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_vars(s: str) -> str:
    if "self.current_obstacle_state" in s and "self.obstacle_state_timeout" in s:
        return s

    anchor = "        self.last_wait_log_time = 0.0\n"
    insert = anchor + """
        # =========================
        # 障碍物状态：第二步只做全局 STOP
        # /obstacle_state 由 target_3d_monitor_obstacle_light.py 发布。
        # =========================
        self.current_obstacle_state = None
        self.last_obstacle_time = None
        self.obstacle_state_timeout = 0.80
        self.last_obstacle_log_time = 0.0
"""
    if anchor not in s:
        raise RuntimeError("找不到 last_wait_log_time 插入位置")
    return s.replace(anchor, insert, 1)


def ensure_subscription(s: str) -> str:
    if "self.obstacle_sub" in s:
        return s

    anchor = """        self.confirm_sub = self.create_subscription(
            Bool,
            '/confirm_btn',
            self.confirm_callback,
            10
        )

"""
    insert = anchor + """        # 第二步：订阅轻量视觉层发布的障碍物状态。
        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle_state',
            self.obstacle_callback,
            10
        )

"""
    if anchor in s:
        return s.replace(anchor, insert, 1)

    marker = "        # 终端/APP 显式确认"
    if marker in s:
        return s.replace(marker, """        # 第二步：订阅轻量视觉层发布的障碍物状态。
        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle_state',
            self.obstacle_callback,
            10
        )

""" + marker, 1)

    raise RuntimeError("找不到订阅器插入位置")


def replace_or_insert_methods(s: str) -> str:
    pattern = re.compile(
        r"    def obstacle_callback\(self, msg: String\):\n.*?(?=    def target3d_callback\(self, msg: String\):)",
        re.S
    )
    if pattern.search(s):
        return pattern.sub(OBSTACLE_METHODS, s, count=1)

    anchor = "    def target3d_callback(self, msg: String):\n"
    if anchor not in s:
        raise RuntimeError("找不到 target3d_callback，无法插入 obstacle 方法")
    return s.replace(anchor, OBSTACLE_METHODS + anchor, 1)


def ensure_global_loop_guard(s: str) -> str:
    marker = "OBSTACLE GLOBAL STOP priority"
    if marker in s:
        return s

    old = """    def loop(self):
        self.publish_state()

"""
    new = """    def loop(self):
        self.publish_state()

        # OBSTACLE GLOBAL STOP priority.
        # 第二步：运动相关状态下，只要前方进入 STOP 区，状态机立即发布 STOP。
        # 这里不做绕障，不修改底盘控制，只验证“检测到障碍物后 /nav_cmd 能否变 STOP”。
        if self.obstacle_guard_motion_state():
            if self.handle_obstacle_stop_only(f'GLOBAL_{self.state.name}'):
                return

"""
    if old not in s:
        raise RuntimeError("找不到 loop() 开头插入位置")
    return s.replace(old, new, 1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = ensure_vars(s)
    s = ensure_subscription(s)
    s = replace_or_insert_methods(s)
    s = ensure_global_loop_guard(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 第二步状态机全局 STOP 补丁已写入")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 当前逻辑：/obstacle_state level=STOP 且 has_obstacle=true 时，运动状态全局发布 /nav_cmd=STOP")
    print("[OK] 当前不处理 WARN，不做绕障，不改底盘控制")


if __name__ == "__main__":
    main()
