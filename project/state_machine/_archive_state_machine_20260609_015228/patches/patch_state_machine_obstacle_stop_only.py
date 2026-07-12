#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''
patch_state_machine_obstacle_stop_only.py

作用：
  给 /home/sunrise/project/state_machine/main_state_target3d.py 接入 /obstacle_state。
  第一阶段只做“遇障 STOP”，不做绕障、不做调头。
'''

from pathlib import Path
import shutil
import time

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_obstacle_stop_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def insert_obstacle_vars(s: str) -> str:
    if "self.current_obstacle_state" in s:
        return s

    anchor = "        self.last_wait_log_time = 0.0\n"
    insert = '''        self.last_wait_log_time = 0.0

        # =========================
        # 障碍物状态，只做 STOP 优先级保护
        # obstacle_monitor.py 发布 /obstacle_state(JSON)
        # 第一阶段：level == STOP 时暂停导航，避免撞障碍物。
        # =========================
        self.current_obstacle_state = None
        self.last_obstacle_time = None
        self.obstacle_state_timeout = 0.60
        self.last_obstacle_log_time = 0.0
'''
    if anchor not in s:
        raise RuntimeError("找不到 self.last_wait_log_time = 0.0 插入位置")
    return s.replace(anchor, insert, 1)


def insert_subscription(s: str) -> str:
    if "self.obstacle_sub" in s:
        return s

    anchor = '''        self.confirm_sub = self.create_subscription(
            Bool,
            '/confirm_btn',
            self.confirm_callback,
            10
        )

'''
    insert = anchor + '''        self.obstacle_sub = self.create_subscription(
            String,
            '/obstacle_state',
            self.obstacle_callback,
            10
        )

'''
    if anchor not in s:
        raise RuntimeError("找不到 confirm_sub 订阅块")
    return s.replace(anchor, insert, 1)


def insert_methods(s: str) -> str:
    if "def obstacle_callback" in s:
        return s

    anchor = "    def target3d_callback(self, msg: String):\n"
    methods = '''    def obstacle_callback(self, msg: String):
        # 订阅 /obstacle_state，解析 obstacle_monitor.py 输出的 JSON。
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
        if not self.obstacle_state_fresh():
            return False
        level = str(self.current_obstacle_state.get('level', 'UNKNOWN'))
        has_obstacle = bool(self.current_obstacle_state.get('has_obstacle', False))
        return has_obstacle and level == 'STOP'

    def handle_obstacle_stop_only(self, context: str = ''):
        # 第一阶段只做 STOP：如果障碍物进入 STOP 区，直接暂停导航，不做绕行。
        if not self.obstacle_stop_active():
            return False

        self.publish_cmd('STOP')
        self.arrived_ok_count = 0
        self.waiting_after_pulse = False

        now = time.time()
        if now - self.last_obstacle_log_time >= 1.0:
            obs = self.current_obstacle_state or {}
            self.get_logger().warn(
                f'OBSTACLE STOP active {context}: '
                f'C={obs.get("center_near_m", None)}m, '
                f'L={obs.get("left_near_m", None)}m, '
                f'R={obs.get("right_near_m", None)}m, '
                f'free_side={obs.get("free_side", "UNKNOWN")}, '
                f'recommended={obs.get("recommended_cmd", "NONE")}. '
                f'Navigation paused.'
            )
            self.last_obstacle_log_time = now

        return True

'''
    if anchor not in s:
        raise RuntimeError("找不到 target3d_callback 插入位置")
    return s.replace(anchor, methods + anchor, 1)


def patch_handle_nav_logic(s: str) -> str:
    if "self.handle_obstacle_stop_only(prefix + 'NAV')" in s:
        return s

    old = '''        self.publish_target3d_target_id(force=False)

        if self.wait_after_pulse_if_needed():
            return
'''
    new = '''        self.publish_target3d_target_id(force=False)

        # 障碍物 STOP 优先级高于 AprilTag 导航。
        if self.handle_obstacle_stop_only(prefix + 'NAV'):
            return

        if self.wait_after_pulse_if_needed():
            return
'''
    if old not in s:
        raise RuntimeError("找不到 handle_nav_logic 中 publish_target3d_target_id 后的插入位置")
    return s.replace(old, new, 1)


def patch_search_home(s: str) -> str:
    if "self.handle_obstacle_stop_only('SEARCH_HOME')" in s:
        return s

    old = '''        if self.state == State.SEARCH_HOME:
            now = time.time()
            self.publish_target3d_target_id(force=False)

            if self.has_seen_home_once:
'''
    new = '''        if self.state == State.SEARCH_HOME:
            now = time.time()
            self.publish_target3d_target_id(force=False)

            # 搜索 home 时也要避开正前方障碍物，第一阶段只 STOP。
            if self.handle_obstacle_stop_only('SEARCH_HOME'):
                return

            if self.has_seen_home_once:
'''
    if old not in s:
        raise RuntimeError("找不到 SEARCH_HOME 分支插入位置")
    return s.replace(old, new, 1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = insert_obstacle_vars(s)
    s = insert_subscription(s)
    s = insert_methods(s)
    s = patch_handle_nav_logic(s)
    s = patch_search_home(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 状态机已接入 /obstacle_state：第一阶段只做遇障 STOP")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 生效范围：NAV_TO_TAG / RETURN_HOME / SEARCH_HOME")
    print("[OK] level=STOP 且 has_obstacle=true 时发布 /nav_cmd=STOP")


if __name__ == "__main__":
    main()
