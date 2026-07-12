#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_state_machine_wait_confirm_upper_only_step9.py

第九步：修复靠近 AprilTag 后停在 NAV_TO_TAG、无法进入 WAIT_CONFIRM 的问题。

修复：
  对 WAIT_CONFIRM 来说，距离只保留“上限”，不再保留“下限”：
    active target 可见，Z <= wait_confirm_z_upper_m，且 |X| <= wait_confirm_x_limit，
    就认为到达，可以进入 WAIT_CONFIRM。
"""

from pathlib import Path
import shutil
import time

TARGET = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

WAIT_READY_METHOD = '    def target_docking_wait_ready(self):\n        """\n        判断当前是否已经满足“目标对接完成 / 可进入 WAIT_CONFIRM”。\n\n        与旧 arrived 逻辑不同：\n          - 距离只设上限，不设下限；\n          - Z 太小表示已经足够近，不再判成 TOO_CLOSE_BACKWARD_REQUIRED；\n          - X 使用 wait_confirm_x_limit，默认 0.12m，比最终精修 0.05m 更适合投递确认。\n        """\n        if self.state != State.NAV_TO_TAG:\n            return False\n        if not self.target3d_fresh():\n            return False\n        if self.current_target3d is None:\n            return False\n\n        t = self.current_target3d\n        if not t.get(\'valid\', False):\n            return False\n        if int(t.get(\'id\', -999)) != int(self.target_id):\n            return False\n\n        try:\n            x = float(t.get(\'x\', float(\'nan\')))\n            z = float(t.get(\'z\', float(\'nan\')))\n        except Exception:\n            return False\n\n        if not math.isfinite(x) or not math.isfinite(z):\n            return False\n\n        return (z <= self.wait_confirm_z_upper_m) and (abs(x) <= self.wait_confirm_x_limit)\n\n'


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_wait_confirm_upper_only_step9_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_params(s: str) -> str:
    if "self.wait_confirm_z_upper_m" in s and "self.wait_confirm_x_limit" in s:
        return s

    anchor = "        self.arrived_x_limit = 0.05\n"
    insert = anchor + """        # 第九步：WAIT_CONFIRM 距离只保留上限，不再保留下限。
        # 只要已经足够近，就允许进入 WAIT_CONFIRM；过近不再强制 BACKWARD。
        self.wait_confirm_z_upper_m = 0.55
        self.wait_confirm_x_limit = 0.12
"""
    if anchor not in s:
        raise RuntimeError("找不到 self.arrived_x_limit = 0.05 插入位置")
    return s.replace(anchor, insert, 1)


def ensure_wait_ready_method(s: str) -> str:
    if "def target_docking_wait_ready" in s:
        return s

    for anchor in [
        "    def obstacle_callback(self, msg: String):\n",
        "    def target3d_callback(self, msg: String):\n",
    ]:
        if anchor in s:
            return s.replace(anchor, WAIT_READY_METHOD + anchor, 1)

    raise RuntimeError("找不到 obstacle_callback 或 target3d_callback，无法插入 target_docking_wait_ready")


def patch_obstacle_hold_skip(s: str) -> str:
    if "target_docking_wait_ready():" in s and "Skip obstacle hold" in s:
        return s

    old = """        if not self.obstacle_stop_active():
            return False

        self.publish_cmd('STOP')
"""
    new = """        # 第九步：如果已经满足目标对接完成条件，不让 obstacle hold 抢占。
        # 否则会出现 target 已经 Z 很近，但状态机一直停在 NAV_TO_TAG，无法进入 WAIT_CONFIRM。
        if self.target_docking_wait_ready():
            self.get_logger().info(
                'Skip obstacle hold: target docking wait-ready, let NAV logic enter WAIT_CONFIRM.'
            )
            return False

        if not self.obstacle_stop_active():
            return False

        self.publish_cmd('STOP')
"""
    if old not in s:
        raise RuntimeError("找不到 handle_obstacle_stop_only 中的 obstacle_stop_active 片段")
    return s.replace(old, new, 1)


def patch_refresh_fields(s: str) -> str:
    old = """        t['distance_stage_by_z'] = stage
        t['arrived_xy_ok'] = (stage == 'ARRIVED' and ax <= self.arrived_x_limit)
        t['need_back_to_final_align'] = (stage == 'ARRIVED' and ax > self.arrived_x_limit)

        if stage == 'TOO_CLOSE':
            t['lateral_control_zone_by_xz'] = 'TOO_CLOSE_BACKWARD_REQUIRED'
        elif t['arrived_xy_ok']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_LATERAL_OK'
        elif t['need_back_to_final_align']:
"""
    new = """        t['distance_stage_by_z'] = stage

        # 第九步：WAIT_CONFIRM 的距离判据只保留上限。
        # 只要 Z <= wait_confirm_z_upper_m 且横向误差在 wait_confirm_x_limit 内，
        # 就认为可以进入 WAIT_CONFIRM；Z 过小不再要求倒车回 FINAL_ALIGN。
        wait_z_ok = (math.isfinite(z) and z <= self.wait_confirm_z_upper_m)
        wait_x_ok = (ax <= self.wait_confirm_x_limit)

        t['arrived_xy_ok'] = bool(wait_z_ok and wait_x_ok)
        t['need_back_to_final_align'] = False

        if t['arrived_xy_ok']:
            t['lateral_control_zone_by_xz'] = 'ARRIVED_LATERAL_OK_UPPER_ONLY'
        elif stage == 'TOO_CLOSE':
            t['lateral_control_zone_by_xz'] = 'TOO_CLOSE_BUT_NOT_X_ALIGNED'
        elif t['need_back_to_final_align']:
"""
    if old not in s:
        if "ARRIVED_LATERAL_OK_UPPER_ONLY" in s:
            return s
        raise RuntimeError("找不到 refresh_target3d_decision_fields 中的 arrived/TOO_CLOSE 片段")
    return s.replace(old, new, 1)


def patch_decide_too_close(s: str) -> str:
    old = """        if stage == 'TOO_CLOSE':
            return 'MICRO_BACKWARD', 'TOO_CLOSE_BACKWARD', False, True, False
"""
    new = """        if stage == 'TOO_CLOSE':
            # 第九步：过近但尚未满足 X 对齐时，先 STOP，不再强制倒车。
            # 如果满足 arrived_xy_ok，上面已经提前返回 ARRIVED_CANDIDATE。
            return 'STOP', 'TOO_CLOSE_STOP_NOT_WAIT_READY', False, False, True
"""
    if old not in s:
        if "TOO_CLOSE_STOP_NOT_WAIT_READY" in s:
            return s
        raise RuntimeError("找不到 decide_nav_cmd_by_target3d 中 TOO_CLOSE 返回片段")
    return s.replace(old, new, 1)


def main():
    if not TARGET.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {TARGET}")

    backup = backup_file(TARGET)

    s = TARGET.read_text(encoding="utf-8")
    s = ensure_params(s)
    s = ensure_wait_ready_method(s)
    s = patch_obstacle_hold_skip(s)
    s = patch_refresh_fields(s)
    s = patch_decide_too_close(s)

    TARGET.write_text(s, encoding="utf-8")

    print("[OK] 第九步 WAIT_CONFIRM upper-only 补丁已写入")
    print(f"[OK] 备份文件: {backup}")
    print("[OK] 规则：Z <= 0.55m 且 |X| <= 0.12m 时，进入 ARRIVED_CANDIDATE / WAIT_CONFIRM")
    print("[OK] target_docking_wait_ready=True 时，obstacle hold 不再抢占 WAIT_CONFIRM")


if __name__ == "__main__":
    main()
