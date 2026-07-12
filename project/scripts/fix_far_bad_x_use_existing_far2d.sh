#!/usr/bin/env bash
set -euo pipefail

STATE_DIR="/home/sunrise/project/state_machine"
STATE_FILE="${STATE_DIR}/main_state_target3d.py"
SCRIPT_DIR="/home/sunrise/project/scripts"

echo "[STEP] route far bad 3D-X SEARCH to existing FAR_2D logic"

if [ ! -f "$STATE_FILE" ]; then
  echo "[ERROR] missing $STATE_FILE"
  exit 1
fi

cd "$STATE_DIR"

BACKUP="main_state_target3d_backup_before_far_bad_x_use_far2d_$(date +%Y%m%d_%H%M%S).py"
cp main_state_target3d.py "$BACKUP"
echo "[OK] backup: $STATE_DIR/$BACKUP"

python3 - <<'PY'
from pathlib import Path

p = Path("main_state_target3d.py")
s = p.read_text()
changed = []

# Do not modify decide_far_2d_cmd(): keep original 2D u_error/deadband/direction rules.
# Only prevent far APPROACH with extreme/unreliable 3D X from directly issuing SEARCH_LEFT/RIGHT.
old = """            if x > 0:
                return 'SEARCH_RIGHT', 'APPROACH_TURN_FOR_BAD_X_RIGHT', False, False, False
            else:
                return 'SEARCH_LEFT', 'APPROACH_TURN_FOR_BAD_X_LEFT', False, False, False
"""
new = """            if z > 3.0:
                return 'STOP', 'APPROACH_FAR_BAD_X_USE_FAR_2D', False, False, True
            if x > 0:
                return 'SEARCH_RIGHT', 'APPROACH_TURN_FOR_BAD_X_RIGHT', False, False, False
            else:
                return 'SEARCH_LEFT', 'APPROACH_TURN_FOR_BAD_X_LEFT', False, False, False
"""

if old in s:
    s = s.replace(old, new)
    changed.append("far z>3 bad X no longer direct SEARCH; mark bad_alignment for FAR_2D")
elif "APPROACH_FAR_BAD_X_USE_FAR_2D" in s:
    changed.append("far bad X guard already exists")
else:
    raise SystemExit("[ERROR] cannot find APPROACH bad-X SEARCH block")

# Extend the existing bad_alignment handler to call the already-existing FAR_2D logic.
# This preserves far_2d_center_x_px, far_2d_deadband_px, and MICRO_LEFT/RIGHT direction rules.
old2 = """            if phase in ['DEPTH_INVALID', 'OUT_OF_RANGE'] and self.handle_far_2d_guidance(
                State.RETURN_HOME if is_return else State.NAV_TO_TAG,
                allow_with_target3d=True
            ):
                return
"""
new2 = """            if phase in ['DEPTH_INVALID', 'OUT_OF_RANGE', 'APPROACH_FAR_BAD_X_USE_FAR_2D'] and self.handle_far_2d_guidance(
                State.RETURN_HOME if is_return else State.NAV_TO_TAG,
                allow_with_target3d=True
            ):
                return
"""

if old2 in s:
    s = s.replace(old2, new2)
    changed.append("bad_alignment handler now lets existing FAR_2D handle far bad X")
elif "'APPROACH_FAR_BAD_X_USE_FAR_2D'" in s:
    changed.append("bad_alignment handler already includes APPROACH_FAR_BAD_X_USE_FAR_2D")
else:
    raise SystemExit("[ERROR] cannot find bad_alignment FAR_2D handler")

p.write_text(s)
print("[OK] patch complete")
for item in changed:
    print("[INFO]", item)
PY

python3 -m py_compile main_state_target3d.py
echo "[OK] py_compile passed"

echo "[CHECK] FAR_2D rules and new far-bad-X route:"
grep -n "far_2d_center_x_px\\|far_2d_deadband_px\\|FAR_2D_CORRECT\\|FAR_2D_FORWARD\\|APPROACH_FAR_BAD_X_USE_FAR_2D\\|APPROACH_TURN_FOR_BAD_X" main_state_target3d.py | head -120

echo "[STEP] restart target3d closed loop"
cd "$SCRIPT_DIR"
tmux kill-session -t target3d_test 2>/dev/null || true
bash start_target3d_closed_loop_tmux.sh

echo "[DONE] far bad 3D-X now uses existing FAR_2D rules"
