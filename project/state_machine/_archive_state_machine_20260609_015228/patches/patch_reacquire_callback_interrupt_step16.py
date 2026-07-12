#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
patch_reacquire_callback_interrupt_step16.py

Step16：进一步改善“搜索旋转扫到 ID 后偶尔还会继续转几下”。

基于 Step15 的增强：
  1. REACQUIRE 中不只等待 valid=true 的 3D 数据；
     只要 /target_3d 报告当前 target_id 且 span_x 足够，也视为扫到目标；
  2. target3d_callback 在 valid 判断之前就可以中断 REACQUIRE；
  3. 命中后 STOP burst 连续发布，减少 ROS/底盘脉冲拖尾；
  4. settle 时间由默认 0.45s 提高到 0.75s。

只修改：
  /home/sunrise/project/state_machine/main_state_target3d.py
"""

from pathlib import Path
import shutil
import time
import re

STATE = Path("/home/sunrise/project/state_machine/main_state_target3d.py")
FORCE_METHOD = '    def force_exit_reacquire_on_target_hit(self, t, source: str = \'target3d_callback\'):\n        """\n        Step16: REACQUIRE_TARGET 搜索中，只要 target_3d_callback 收到当前目标，\n        立即抢占退出搜索态，并先 STOP 一个 settle 窗口。\n\n        相比 Step15 的增强：\n          1. 不只接受 valid=true 的 3D 命中；\n          2. REACQUIRE_TARGET 中，只要 id 匹配且 2D span_x 足够，也认为“已经扫到目标”；\n          3. 命中后连续发布 STOP burst，减少偶发搜索脉冲拖尾；\n          4. STOP settle 从 0.45s 建议提高到 0.75s。\n        """\n        if self.state != State.REACQUIRE_TARGET:\n            return False\n\n        if t is None:\n            return False\n\n        try:\n            tid = int(t.get(\'id\', -999))\n        except Exception:\n            return False\n\n        if tid != int(self.target_id):\n            return False\n\n        valid = bool(t.get(\'valid\', False))\n\n        try:\n            span_x = float(t.get(\'span_x\', float(\'nan\')))\n        except Exception:\n            span_x = float(\'nan\')\n\n        try:\n            dvs = str(t.get(\'docking_visual_state\', \'NORMAL_TRACKING\'))\n        except Exception:\n            dvs = \'NORMAL_TRACKING\'\n\n        docking_visual_visible = bool(t.get(\'docking_visual_visible\', False)) or dvs.startswith(\'DOCKING_CLOSE\')\n\n        min_span = float(getattr(self, \'reacquire_hit_min_span_px\', 25.0))\n        has_2d_hit = bool(math.isfinite(span_x) and span_x >= min_span)\n\n        # valid=true：3D 命中；\n        # docking_visual_visible / span_x 足够：2D 已扫到目标，也应立即停止搜索。\n        if not (valid or docking_visual_visible or has_2d_hit):\n            return False\n\n        try:\n            if int(self.target_id) == 0 and hasattr(State, \'RETURN_HOME\'):\n                default_return_state = State.RETURN_HOME\n            else:\n                default_return_state = State.NAV_TO_TAG\n        except Exception:\n            default_return_state = State.NAV_TO_TAG\n\n        return_state = getattr(self, \'reacquire_return_state\', default_return_state)\n        if not isinstance(return_state, State):\n            return_state = default_return_state\n\n        self.state = return_state\n        self.reset_pulse_wait()\n        self.waiting_after_pulse = False\n        self.arrived_ok_count = 0\n\n        if hasattr(self, \'reacquire_start_time\'):\n            self.reacquire_start_time = None\n        if hasattr(self, \'last_reacquire_cmd_time\'):\n            self.last_reacquire_cmd_time = 0.0\n        if hasattr(self, \'reacquire_backoff_steps_done\'):\n            self.reacquire_backoff_steps_done = 0\n\n        duration = float(getattr(self, \'reacquire_hit_stop_duration\', 0.75))\n        self.reacquire_hit_stop_until = time.time() + duration\n\n        # STOP burst：尽量抢占上一条 SEARCH_LEFT/RIGHT 的尾部影响。\n        burst_count = int(getattr(self, \'reacquire_hit_stop_burst_count\', 3))\n        burst_interval = float(getattr(self, \'reacquire_hit_stop_burst_interval\', 0.03))\n        for i in range(max(1, burst_count)):\n            self.publish_cmd(\'STOP\')\n            if i < max(1, burst_count) - 1 and burst_interval > 0:\n                time.sleep(burst_interval)\n\n        try:\n            x = float(t.get(\'x\', float(\'nan\')))\n            z = float(t.get(\'z\', float(\'nan\')))\n            u = float(t.get(\'u\', float(\'nan\')))\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET CALLBACK HIT: source={source}, \'\n                f\'found target_id={tid}, valid={valid}, span_x={span_x:.1f}, \'\n                f\'u={u:.1f}, X={x:.3f}, Z={z:.3f}. \'\n                f\'STOP settle {duration:.2f}s, return to {self.state.name}.\'\n            )\n        except Exception:\n            self.get_logger().info(\n                f\'REACQUIRE_TARGET CALLBACK HIT: source={source}, \'\n                f\'found target_id={tid}, valid={valid}, span_x={span_x:.1f}. \'\n                f\'STOP settle {duration:.2f}s, return to {self.state.name}.\'\n            )\n\n        return True\n\n'
EARLY_BRANCH = "        # Step16: REACQUIRE 搜索态下，如果 /target_3d 已经报告当前 ID，\n        # 即使 3D valid 暂时为 false，只要 2D span_x 足够，也立即停止搜索。\n        # 这解决“UI 已刷新 last_target_3d_update，但小车仍继续转几下”的偶发现象。\n        if self.state == State.REACQUIRE_TARGET:\n            try:\n                span_x_for_hit = float(data.get('span_x', float('nan')))\n            except Exception:\n                span_x_for_hit = float('nan')\n\n            try:\n                x_for_hit = float(data.get('x', float('nan')))\n                z_for_hit = float(data.get('z', float('nan')))\n                u_for_hit = float(data.get('u', float('nan')))\n                v_for_hit = float(data.get('v', float('nan')))\n            except Exception:\n                x_for_hit = float('nan')\n                z_for_hit = float('nan')\n                u_for_hit = float('nan')\n                v_for_hit = float('nan')\n\n            docking_visual_state_for_hit = str(data.get('docking_visual_state', 'NORMAL_TRACKING'))\n            docking_visual_visible_for_hit = bool(data.get('docking_visual_visible', False)) or docking_visual_state_for_hit.startswith('DOCKING_CLOSE')\n            valid_for_hit = bool(data.get('valid', False))\n            min_span_for_hit = float(getattr(self, 'reacquire_hit_min_span_px', 25.0))\n\n            if valid_for_hit or docking_visual_visible_for_hit or (\n                math.isfinite(span_x_for_hit) and span_x_for_hit >= min_span_for_hit\n            ):\n                t_hit = {\n                    'id': tag_id,\n                    'x': x_for_hit,\n                    'z': z_for_hit,\n                    'u': u_for_hit,\n                    'v': v_for_hit,\n                    'span_x': span_x_for_hit,\n                    'valid': valid_for_hit,\n                    'docking_visual_state': docking_visual_state_for_hit,\n                    'docking_visual_visible': docking_visual_visible_for_hit,\n                }\n                if self.force_exit_reacquire_on_target_hit(t_hit, source='target3d_callback_early_2d_hit'):\n                    return\n\n"


def backup_file(path: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.stem}_backup_before_reacquire_callback_interrupt_step16_{ts}{path.suffix}")
    shutil.copy2(path, backup)
    return backup


def ensure_params(s: str) -> str:
    # 参数可重复执行，避免重复插入。
    params_needed = [
        "self.reacquire_hit_stop_duration",
        "self.reacquire_hit_min_span_px",
        "self.reacquire_hit_stop_burst_count",
        "self.reacquire_hit_stop_burst_interval",
    ]
    if all(p in s for p in params_needed):
        # 如果已有 duration=0.45，顺手改成 0.75。
        s = s.replace("self.reacquire_hit_stop_duration = 0.45", "self.reacquire_hit_stop_duration = 0.75")
        return s

    insert = """        # Step16: REACQUIRE 命中后的抢占停止参数。\n        self.reacquire_hit_stop_duration = 0.75\n        self.reacquire_hit_stop_until = 0.0\n        self.reacquire_hit_min_span_px = 25.0\n        self.reacquire_hit_stop_burst_count = 3\n        self.reacquire_hit_stop_burst_interval = 0.03\n"""

    anchors = [
        "        self.reacquire_hit_stop_duration = 0.45\n",
        "        self.reacquire_hit_stop_duration = 0.75\n",
        "        self.last_reacquire_cmd_time = 0.0\n",
        "        self.reacquire_start_time = None\n",
        "        self.current_target3d = None\n",
    ]

    for anchor in anchors:
        if anchor in s:
            if "self.reacquire_hit_stop_duration" in anchor:
                # 替换已有 Step15 参数块附近，只插缺失参数。
                s = s.replace("self.reacquire_hit_stop_duration = 0.45", "self.reacquire_hit_stop_duration = 0.75")
                pos = s.find(anchor.replace("0.45", "0.75"))
                line_end = s.find("\n", pos)
                extra = """\n        self.reacquire_hit_min_span_px = 25.0\n        self.reacquire_hit_stop_burst_count = 3\n        self.reacquire_hit_stop_burst_interval = 0.03\n"""
                if "self.reacquire_hit_min_span_px" not in s:
                    s = s[:line_end+1] + extra + s[line_end+1:]
                return s
            return s.replace(anchor, anchor + insert, 1)

    return s


def replace_force_method(s: str) -> str:
    pattern = re.compile(
        r"    def force_exit_reacquire_on_target_hit\(self, t, source: str = 'target3d_callback'\):\n.*?(?=\n    def )",
        re.S
    )
    if pattern.search(s):
        return pattern.sub(FORCE_METHOD.rstrip() + "\n", s, count=1)

    # 没有 Step15 方法则插入到 loop 前。
    anchor = "    def loop(self):\n"
    if anchor not in s:
        raise RuntimeError("找不到 def loop(self)，无法插入 force_exit_reacquire_on_target_hit")
    return s.replace(anchor, FORCE_METHOD + anchor, 1)


def insert_early_branch(s: str) -> str:
    if "target3d_callback_early_2d_hit" in s:
        return s

    cb_start = s.find("    def target3d_callback")
    if cb_start == -1:
        raise RuntimeError("找不到 def target3d_callback")

    cb_end = s.find("\n    def ", cb_start + 5)
    if cb_end == -1:
        cb_end = len(s)

    block = s[cb_start:cb_end]

    anchor = """        if tag_id != int(self.target_id):\n            return\n\n"""
    if anchor not in block:
        raise RuntimeError("target3d_callback 中找不到 tag_id != self.target_id 判断位置")

    block2 = block.replace(anchor, anchor + EARLY_BRANCH, 1)
    return s[:cb_start] + block2 + s[cb_end:]


def ensure_loop_settle(s: str) -> str:
    if "REACQUIRE_CALLBACK_STOP_SETTLE" in s:
        return s

    anchor = "    def loop(self):\n"
    idx = s.find(anchor)
    if idx == -1:
        raise RuntimeError("找不到 def loop(self)")

    insert_pos = idx + len(anchor)
    guard = """        # REACQUIRE_CALLBACK_STOP_SETTLE\n        # REACQUIRE 命中后短暂持续发布 STOP，消除 SEARCH_LEFT/RIGHT 拖尾。\n        if time.time() < float(getattr(self, 'reacquire_hit_stop_until', 0.0)):\n            self.publish_cmd('STOP')\n            return\n\n"""
    return s[:insert_pos] + guard + s[insert_pos:]


def main():
    if not STATE.exists():
        raise SystemExit(f"[ERROR] 文件不存在: {STATE}")

    backup = backup_file(STATE)

    s = STATE.read_text(encoding="utf-8")
    s = ensure_params(s)
    s = replace_force_method(s)
    s = insert_early_branch(s)
    s = ensure_loop_settle(s)
    STATE.write_text(s, encoding="utf-8")

    print("[OK] Step16 REACQUIRE callback interrupt enhanced 补丁已写入")
    print(f"[OK] backup: {backup}")
    print("[OK] REACQUIRE 中当前 ID 的 2D hit 也会立即 STOP")
    print("[OK] STOP settle=0.75s, STOP burst=3")


if __name__ == "__main__":
    main()
