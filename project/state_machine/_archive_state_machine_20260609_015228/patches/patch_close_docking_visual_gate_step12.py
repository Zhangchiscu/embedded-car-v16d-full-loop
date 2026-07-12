#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_close_docking_visual_gate_step12.py

Step12：近距离 AprilTag 单独视觉判别，不再污染全局 REACQUIRE / obstacle / 正常导航逻辑。

设计目标：
  1. AprilTag 还在 2D 图像里时，不把它当成“真正丢目标”；
  2. 近距离对接阶段不再依赖不稳定的 3D 深度 / 障碍物 ROI；
  3. 只在 NAV_TO_TAG 且 active target 是 ID2 时生效，不影响 RETURN_HOME / SEARCH_HOME；
  4. 不再加入周期性后退 / 左右长扫 / 复杂 REACQUIRE 动作。

修改文件：
  /home/sunrise/project/vision/target_3d_monitor.py
  /home/sunrise/project/state_machine/main_state_target3d.py
"""

from pathlib import Path
import shutil
import time

VISION = Path("/home/sunrise/project/vision/target_3d_monitor.py")
STATE = Path("/home/sunrise/project/state_machine/main_state_target3d.py")

DOCKING_COMPUTE_BLOCK = "\n        # Step12: 近距离 AprilTag 视觉判别。\n        # 目的：把“近距离目标仍在画面中，但 3D/深度不稳定”的情况单独标出来，\n        # 避免状态机误判为真正丢目标，进而触发 REACQUIRE / 后退 / 原地乱转。\n        try:\n            image_center_u = float(cx) if np.isfinite(cx) else (float(depth_w) * 0.5)\n        except Exception:\n            image_center_u = float(depth_w) * 0.5\n\n        try:\n            docking_u_error_px = float(u) - float(image_center_u)\n        except Exception:\n            docking_u_error_px = float('nan')\n\n        docking_span_close = (\n            bool(self.docking_visual_enable)\n            and np.isfinite(span_x)\n            and float(span_x) >= float(self.docking_visual_close_span_px)\n        )\n        docking_span_confirm = (\n            bool(self.docking_visual_enable)\n            and np.isfinite(span_x)\n            and float(span_x) >= float(self.docking_visual_confirm_span_px)\n        )\n        docking_z_close = (\n            bool(self.docking_visual_enable)\n            and bool(valid)\n            and np.isfinite(Z)\n            and float(Z) <= float(self.docking_visual_close_z_m)\n        )\n        docking_z_confirm = (\n            bool(self.docking_visual_enable)\n            and bool(valid)\n            and np.isfinite(Z)\n            and float(Z) <= float(self.docking_visual_confirm_z_m)\n        )\n        docking_visual_close_visible = bool(docking_span_close or docking_z_close)\n        docking_visual_center_ok = (\n            docking_visual_close_visible\n            and np.isfinite(docking_u_error_px)\n            and abs(float(docking_u_error_px)) <= float(self.docking_visual_center_deadband_px)\n        )\n        docking_visual_confirm_ready = bool(\n            docking_visual_close_visible\n            and docking_visual_center_ok\n            and (docking_z_confirm or docking_span_confirm)\n        )\n\n        if not docking_visual_close_visible:\n            docking_visual_state = 'NORMAL_TRACKING'\n        elif docking_visual_confirm_ready:\n            docking_visual_state = 'DOCKING_CLOSE_CENTER_OK'\n        elif docking_visual_center_ok:\n            docking_visual_state = 'DOCKING_CLOSE_CENTER_NOT_READY'\n        elif np.isfinite(docking_u_error_px) and docking_u_error_px > 0:\n            docking_visual_state = 'DOCKING_CLOSE_OFFCENTER_RIGHT'\n        else:\n            docking_visual_state = 'DOCKING_CLOSE_OFFCENTER_LEFT'\n"
DOCKING_GATE_METHOD = '    def handle_close_docking_visual_gate(self, is_return: bool = False):\n        """\n        Step12: 近距离 AprilTag 视觉门控。\n\n        只在 NAV_TO_TAG 生效，不影响 RETURN_HOME / SEARCH_HOME。\n\n        规则：\n          - DOCKING_CLOSE_CENTER_OK:\n                认为近距离目标已经可见且居中，连续确认后进入 WAIT_CONFIRM。\n          - DOCKING_CLOSE_OFFCENTER_LEFT/RIGHT:\n                只 STOP，不进 REACQUIRE，不后退，不原地乱修。\n          - DOCKING_CLOSE_CENTER_NOT_READY:\n                如果 3D 仍 valid，则交给原 X/Z 导航；\n                如果 3D invalid，则 STOP 等待稳定。\n        """\n        if is_return:\n            return False\n        if self.state != State.NAV_TO_TAG:\n            return False\n        if not self.target3d_fresh():\n            return False\n        if self.current_target3d is None:\n            return False\n\n        t = self.current_target3d\n        dvs = str(t.get(\'docking_visual_state\', \'NORMAL_TRACKING\'))\n\n        if not dvs.startswith(\'DOCKING_CLOSE\'):\n            return False\n\n        u_err = float(t.get(\'docking_visual_u_error_px\', float(\'nan\')))\n        confirm_ready = bool(t.get(\'docking_visual_confirm_ready\', False))\n        center_ok = bool(t.get(\'docking_visual_center_ok\', False))\n\n        if dvs == \'DOCKING_CLOSE_CENTER_OK\' and confirm_ready and center_ok:\n            self.arrived_ok_count += 1\n            self.publish_cmd(\'STOP\')\n            self.waiting_after_pulse = False\n\n            self.get_logger().info(\n                f\'DOCKING_VISUAL_GATE center-ok: \'\n                f\'u_error={u_err:.1f}px, \'\n                f\'arrived_count={self.arrived_ok_count}/{self.arrived_confirm_frames}. \'\n                f\'Preparing WAIT_CONFIRM.\'\n            )\n\n            if self.arrived_ok_count >= self.arrived_confirm_frames:\n                self.reset_pulse_wait()\n                self.arrived_ok_count = 0\n                self.back_recover_steps = 0\n                self.state = State.WAIT_CONFIRM\n                self.wait_start_time = time.time()\n                self.get_logger().info(\n                    \'DOCKING_VISUAL_GATE -> STATE=WAIT_CONFIRM\'\n                )\n            return True\n\n        if dvs in [\'DOCKING_CLOSE_OFFCENTER_LEFT\', \'DOCKING_CLOSE_OFFCENTER_RIGHT\']:\n            self.arrived_ok_count = 0\n            self.publish_cmd(\'STOP\')\n            self.waiting_after_pulse = False\n            self.get_logger().warn(\n                f\'DOCKING_VISUAL_GATE offcenter: state={dvs}, \'\n                f\'u_error={u_err:.1f}px. STOP only; no REACQUIRE/backoff.\'\n            )\n            return True\n\n        if dvs == \'DOCKING_CLOSE_CENTER_NOT_READY\' and not t.get(\'valid\', False):\n            self.arrived_ok_count = 0\n            self.publish_cmd(\'STOP\')\n            self.waiting_after_pulse = False\n            self.get_logger().info(\n                f\'DOCKING_VISUAL_GATE center visible but 3D invalid/not confirm-ready: \'\n                f\'u_error={u_err:.1f}px. STOP and wait.\'\n            )\n            return True\n\n        # close visible but 3D still valid and not confirm-ready:\n        # hand back to normal X/Z navigation.\n        return False\n\n'


def backup_file(path: Path, tag: str) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_{tag}_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def patch_vision_declare_params(s: str) -> str:
    if "docking_visual_close_span_px" in s and "docking_visual_confirm_span_px" in s:
        return s

    anchor = "        self.declare_parameter('obstacle_target_exclusion_ignore_warn', True)\n"
    if anchor not in s:
        anchor = "        self.declare_parameter('print_interval', 0.5)\n"

    insert = anchor + """\n        # Step12: 近距离 AprilTag 对接视觉门控。\n        # 这组参数只负责识别“目标近距离可见”，不直接控制底盘。\n        self.declare_parameter('docking_visual_enable', True)\n        self.declare_parameter('docking_visual_close_z_m', 0.75)\n        self.declare_parameter('docking_visual_confirm_z_m', 0.45)\n        self.declare_parameter('docking_visual_close_span_px', 190.0)\n        self.declare_parameter('docking_visual_confirm_span_px', 260.0)\n        self.declare_parameter('docking_visual_center_deadband_px', 180.0)\n"""
    if anchor not in s:
        raise RuntimeError("target_3d_monitor.py: 找不到参数声明插入位置")
    return s.replace(anchor, insert, 1)


def patch_vision_read_params(s: str) -> str:
    if "self.docking_visual_enable" in s:
        return s

    anchor = "        self.obstacle_target_exclusion_ignore_warn = bool(self.get_parameter('obstacle_target_exclusion_ignore_warn').value)\n"
    if anchor not in s:
        anchor = "        self.print_interval = float(self.get_parameter('print_interval').value)\n"

    insert = anchor + """\n        # Step12: 近距离 AprilTag 对接视觉门控参数读取。\n        self.docking_visual_enable = bool(self.get_parameter('docking_visual_enable').value)\n        self.docking_visual_close_z_m = float(self.get_parameter('docking_visual_close_z_m').value)\n        self.docking_visual_confirm_z_m = float(self.get_parameter('docking_visual_confirm_z_m').value)\n        self.docking_visual_close_span_px = float(self.get_parameter('docking_visual_close_span_px').value)\n        self.docking_visual_confirm_span_px = float(self.get_parameter('docking_visual_confirm_span_px').value)\n        self.docking_visual_center_deadband_px = float(self.get_parameter('docking_visual_center_deadband_px').value)\n"""
    if anchor not in s:
        raise RuntimeError("target_3d_monitor.py: 找不到参数读取插入位置")
    return s.replace(anchor, insert, 1)


def patch_vision_compute_block(s: str) -> str:
    if "docking_visual_state = 'DOCKING_CLOSE_CENTER_OK'" in s:
        return s

    anchor = "        # 组装输出 JSON。\n"
    if anchor not in s:
        raise RuntimeError("target_3d_monitor.py: 找不到组装输出 JSON 插入位置")
    return s.replace(anchor, DOCKING_COMPUTE_BLOCK + "\n" + anchor, 1)


def patch_vision_data_fields(s: str) -> str:
    if "'docking_visual_state': docking_visual_state" in s:
        return s

    anchor = "            'span_x_usage': 'observe_only_not_for_distance_control',\n"
    insert = anchor + """\n            # Step12: 近距离 AprilTag 对接视觉门控字段。\n            'docking_visual_state': docking_visual_state,\n            'docking_visual_close_visible': bool(docking_visual_close_visible),\n            'docking_visual_center_ok': bool(docking_visual_center_ok),\n            'docking_visual_confirm_ready': bool(docking_visual_confirm_ready),\n            'docking_visual_u_error_px': float(docking_u_error_px),\n            'docking_visual_center_deadband_px': float(self.docking_visual_center_deadband_px),\n            'docking_visual_close_span_px': float(self.docking_visual_close_span_px),\n            'docking_visual_confirm_span_px': float(self.docking_visual_confirm_span_px),\n"""
    if anchor not in s:
        raise RuntimeError("target_3d_monitor.py: 找不到 span_x_usage 字段插入位置")
    return s.replace(anchor, insert, 1)


def patch_vision(s: str) -> str:
    s = patch_vision_declare_params(s)
    s = patch_vision_read_params(s)
    s = patch_vision_compute_block(s)
    s = patch_vision_data_fields(s)
    return s


def patch_state_accept_visual_invalid(s: str) -> str:
    if "docking_visual_visible = docking_visual_state.startswith('DOCKING_CLOSE')" in s:
        return s

    old = """        valid = bool(data.get('valid', False))\n        if not valid:\n            return\n"""
    new = """        # Step12: 即使 3D depth 无效，只要 AprilTag 2D 已进入 close docking visual gate，\n        # 也要接收这帧，避免把“近距离可见但深度不稳”误判为目标丢失。\n        docking_visual_state = str(data.get('docking_visual_state', 'NORMAL_TRACKING'))\n        docking_visual_visible = docking_visual_state.startswith('DOCKING_CLOSE')\n\n        valid = bool(data.get('valid', False))\n        if (not valid) and (not docking_visual_visible):\n            return\n"""
    if old not in s:
        raise RuntimeError("main_state_target3d.py: 找不到 valid=False return 片段")
    s = s.replace(old, new, 1)

    old2 = """        if not math.isfinite(x) or not math.isfinite(z):\n            return\n"""
    new2 = """        if (not math.isfinite(x) or not math.isfinite(z)) and (not docking_visual_visible):\n            return\n"""
    if old2 not in s:
        raise RuntimeError("main_state_target3d.py: 找不到 finite x/z return 片段")
    s = s.replace(old2, new2, 1)

    return s


def patch_state_t_fields(s: str) -> str:
    if "'docking_visual_state': docking_visual_state" in s:
        return s

    anchor = "            'span_x': float(data.get('span_x', float('nan'))),\n"
    insert = anchor + """            # Step12: 近距离 AprilTag 视觉门控字段。\n            'docking_visual_state': docking_visual_state,\n            'docking_visual_visible': bool(docking_visual_visible),\n            'docking_visual_center_ok': bool(data.get('docking_visual_center_ok', False)),\n            'docking_visual_confirm_ready': bool(data.get('docking_visual_confirm_ready', False)),\n            'docking_visual_u_error_px': float(data.get('docking_visual_u_error_px', float('nan'))),\n"""
    if anchor not in s:
        raise RuntimeError("main_state_target3d.py: 找不到 t['span_x'] 插入位置")
    return s.replace(anchor, insert, 1)


def patch_state_insert_gate_method(s: str) -> str:
    if "def handle_close_docking_visual_gate" in s:
        return s

    anchor = "    def handle_nav_logic(self, is_return: bool = False):\n"
    if anchor not in s:
        raise RuntimeError("main_state_target3d.py: 找不到 handle_nav_logic 插入位置")
    return s.replace(anchor, DOCKING_GATE_METHOD + anchor, 1)


def patch_state_call_gate(s: str) -> str:
    if "self.handle_close_docking_visual_gate(is_return=is_return)" in s:
        return s

    old = """        if self.wait_after_pulse_if_needed():\n            return\n\n        if not self.target3d_fresh():\n"""
    new = """        if self.wait_after_pulse_if_needed():\n            return\n\n        # Step12: 近距离 AprilTag 视觉门控优先于“丢目标/重捕获”判断。\n        # 只要 close docking 2D 可见，就不要误进 REACQUIRE。\n        if self.handle_close_docking_visual_gate(is_return=is_return):\n            return\n\n        if not self.target3d_fresh():\n"""
    if old not in s:
        raise RuntimeError("main_state_target3d.py: 找不到 handle_nav_logic 中 wait_after_pulse 后插入位置")
    return s.replace(old, new, 1)


def patch_state(s: str) -> str:
    s = patch_state_accept_visual_invalid(s)
    s = patch_state_t_fields(s)
    s = patch_state_insert_gate_method(s)
    s = patch_state_call_gate(s)
    return s


def main():
    if not VISION.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {VISION}")
    if not STATE.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {STATE}")

    b1 = backup_file(VISION, "close_docking_visual_gate_step12")
    b2 = backup_file(STATE, "close_docking_visual_gate_step12")

    vs = VISION.read_text(encoding="utf-8")
    ss = STATE.read_text(encoding="utf-8")

    vs2 = patch_vision(vs)
    ss2 = patch_state(ss)

    VISION.write_text(vs2, encoding="utf-8")
    STATE.write_text(ss2, encoding="utf-8")

    print("[OK] Step12 close docking visual gate 补丁已写入")
    print(f"[OK] vision backup: {b1}")
    print(f"[OK] state  backup: {b2}")
    print("[OK] 新增 docking_visual_state；近距离 AprilTag 可见时，不再误进 REACQUIRE/后退/乱搜索")
    print("[OK] 请用 compile() 方式检查语法，不要用 py_compile 写 __pycache__")


if __name__ == "__main__":
    main()
