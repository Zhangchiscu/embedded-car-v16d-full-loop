#!/usr/bin/env bash
set -euo pipefail

STATE_DIR="/home/sunrise/project/state_machine"
STATE_FILE="${STATE_DIR}/main_state_target3d.py"
SCRIPT_DIR="/home/sunrise/project/scripts"

echo "[STEP] patch near-tag lateral jitter"

if [ ! -f "$STATE_FILE" ]; then
  echo "[ERROR] missing $STATE_FILE"
  exit 1
fi

cd "$STATE_DIR"

BACKUP="main_state_target3d_backup_before_near_lateral_jitter_$(date +%Y%m%d_%H%M%S).py"
cp main_state_target3d.py "$BACKUP"
echo "[OK] backup: $STATE_DIR/$BACKUP"

python3 - <<'PY'
from pathlib import Path

p = Path("main_state_target3d.py")
s = p.read_text()
changed = []

# 1) Far 2D center deadband: reduce useless left/right correction when tag is visually centered.
if "self.far_2d_deadband_px = 260.0" in s:
    s = s.replace("self.far_2d_deadband_px = 260.0", "self.far_2d_deadband_px = 320.0")
    changed.append("far_2d_deadband 260 -> 320")
elif "self.far_2d_deadband_px = 320.0" in s:
    changed.append("far_2d_deadband already 320")
else:
    changed.append("far_2d_deadband not matched")

# 2) In target3d navigation, if near and roughly centered, prefer FORWARD_SLOW over lateral correction.
near_block = """        # Near-tag anti-jitter: if roughly centered, move slowly forward instead of repeated lateral correction.
        if stage in ['BUFFER', 'APPROACH'] and z <= 1.50 and ax <= 0.24:
            return 'FORWARD_SLOW', 'NEAR_FORWARD_CENTER_TOLERANT_X', False, False, False

"""
if "NEAR_FORWARD_CENTER_TOLERANT_X" not in s:
    marker = "        if stage == 'FINAL_ALIGN':\n"
    idx = s.find(marker)
    if idx == -1:
        raise SystemExit("[ERROR] cannot find FINAL_ALIGN marker")
    s = s[:idx] + near_block + s[idx:]
    changed.append("insert near target forward tolerant block")
else:
    changed.append("near target forward tolerant block already exists")

# 3) In docking visual gate, if u_error is inside a wider deadband, do not keep turning.
docking_block = """            # Near docking anti-jitter:
            # If AprilTag is already near image center, do not keep MICRO_LEFT/MICRO_RIGHT.
            # At very close distance, stop instead of nudging forward.
            near_center_px = 300.0
            try:
                z_now = float(t.get('z', float('nan')))
            except Exception:
                z_now = float('nan')

            if math.isfinite(u_err) and abs(u_err) <= near_center_px:
                if math.isfinite(z_now) and z_now <= 0.45:
                    self.publish_cmd('STOP')
                    self.waiting_after_pulse = False
                    self.get_logger().warn(
                        f'DOCKING_VISUAL_GATE near-center very-close STOP: '
                        f'u_error={u_err:.1f}px, z={z_now:.3f}m.'
                    )
                else:
                    self.publish_cmd('FORWARD_SLOW')
                    self.waiting_after_pulse = False
                    self.get_logger().warn(
                        f'DOCKING_VISUAL_GATE near-center forward slow: '
                        f'u_error={u_err:.1f}px, z={z_now:.3f}m.'
                    )
                return True

"""
if "near-center forward slow" not in s:
    marker = "            if dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':\n"
    idx = s.find(marker)
    if idx == -1:
        raise SystemExit("[ERROR] cannot find docking correction marker")
    s = s[:idx] + docking_block + s[idx:]
    changed.append("insert docking near-center anti-jitter block")
else:
    changed.append("docking near-center anti-jitter block already exists")

# 4) Use actual u_error sign for docking correction direction when outside deadband.
old = """            if dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':
                cmd = 'MICRO_RIGHT'
            else:
                cmd = 'MICRO_LEFT'
"""
new = """            if math.isfinite(u_err):
                cmd = 'MICRO_RIGHT' if u_err > 0 else 'MICRO_LEFT'
            elif dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':
                cmd = 'MICRO_RIGHT'
            else:
                cmd = 'MICRO_LEFT'
"""
if old in s:
    s = s.replace(old, new)
    changed.append("docking correction direction uses u_error sign")
elif "cmd = 'MICRO_RIGHT' if u_err > 0 else 'MICRO_LEFT'" in s:
    changed.append("docking correction direction already uses u_error sign")
else:
    changed.append("docking direction block not matched")

p.write_text(s)
print("[OK] patch complete")
for item in changed:
    print("[INFO]", item)
PY

python3 -m py_compile main_state_target3d.py
echo "[OK] py_compile passed"

echo "[CHECK] related lines:"
grep -n "far_2d_deadband_px\\|NEAR_FORWARD_CENTER_TOLERANT_X\\|near-center\\|MICRO_RIGHT' if u_err" main_state_target3d.py | head -80

echo "[STEP] restart target3d closed loop"
cd "$SCRIPT_DIR"
tmux kill-session -t target3d_test 2>/dev/null || true
bash start_target3d_closed_loop_tmux.sh

echo "[DONE] near-tag lateral jitter patch applied and closed loop restarted"
