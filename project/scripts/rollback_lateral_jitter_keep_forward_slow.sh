#!/usr/bin/env bash
set -euo pipefail

STATE_DIR="/home/sunrise/project/state_machine"
STATE_FILE="${STATE_DIR}/main_state_target3d.py"
SCRIPT_DIR="/home/sunrise/project/scripts"

echo "[STEP] rollback lateral-jitter patch, keep near forward slow safety"

if [ ! -f "$STATE_FILE" ]; then
  echo "[ERROR] missing $STATE_FILE"
  exit 1
fi

cd "$STATE_DIR"

BACKUP="main_state_target3d_backup_before_rollback_lateral_jitter_$(date +%Y%m%d_%H%M%S).py"
cp main_state_target3d.py "$BACKUP"
echo "[OK] backup: $STATE_DIR/$BACKUP"

python3 - <<'PY'
from pathlib import Path

p = Path("main_state_target3d.py")
s = p.read_text()
changed = []

# Restore far 2D deadband to the original value.
if "self.far_2d_deadband_px = 320.0" in s:
    s = s.replace("self.far_2d_deadband_px = 320.0", "self.far_2d_deadband_px = 260.0")
    changed.append("far_2d_deadband 320 -> 260")

# Remove the broad near-tag X tolerant block that bypassed distance-staged lateral thresholds.
block1 = """        # Near-tag anti-jitter: if roughly centered, move slowly forward instead of repeated lateral correction.
        if stage in ['BUFFER', 'APPROACH'] and z <= 1.50 and ax <= 0.24:
            return 'FORWARD_SLOW', 'NEAR_FORWARD_CENTER_TOLERANT_X', False, False, False

"""
if block1 in s:
    s = s.replace(block1, "")
    changed.append("removed NEAR_FORWARD_CENTER_TOLERANT_X block")

# Remove docking near-center block added by the jitter patch.
start = s.find("            # Near docking anti-jitter:")
if start != -1:
    end_marker = "            if math.isfinite(u_err):\n"
    end = s.find(end_marker, start)
    if end != -1:
        s = s[:start] + s[end:]
        changed.append("removed docking near-center anti-jitter block")
    else:
        raise SystemExit("[ERROR] found docking anti-jitter start but cannot find end marker")

# Restore original docking correction direction block if it was changed.
new_block = """            if math.isfinite(u_err):
                cmd = 'MICRO_RIGHT' if u_err > 0 else 'MICRO_LEFT'
            elif dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':
                cmd = 'MICRO_RIGHT'
            else:
                cmd = 'MICRO_LEFT'
"""
old_block = """            if dvs == 'DOCKING_CLOSE_OFFCENTER_RIGHT':
                cmd = 'MICRO_RIGHT'
            else:
                cmd = 'MICRO_LEFT'
"""
if new_block in s:
    s = s.replace(new_block, old_block)
    changed.append("restored original docking correction direction block")

p.write_text(s)
print("[OK] rollback complete")
if changed:
    for item in changed:
        print("[INFO]", item)
else:
    print("[INFO] nothing matched; file may already be clean")
PY

python3 -m py_compile main_state_target3d.py
echo "[OK] py_compile passed"

echo "[CHECK] key lines:"
grep -n "far_2d_deadband_px\\|NEAR_FORWARD_CENTER_TOLERANT_X\\|near-center\\|FAR_2D_FORWARD_WIDE_CENTER\\|FORWARD_SLOW" main_state_target3d.py | head -100

echo "[STEP] restart target3d closed loop"
cd "$SCRIPT_DIR"
tmux kill-session -t target3d_test 2>/dev/null || true
bash start_target3d_closed_loop_tmux.sh

echo "[DONE] lateral-jitter patch rolled back; forward slow safety kept"
