#!/usr/bin/env bash
set -euo pipefail

STATE_DIR="/home/sunrise/project/state_machine"
STATE_FILE="${STATE_DIR}/main_state_target3d.py"
SCRIPT_DIR="/home/sunrise/project/scripts"

echo "[STEP] patch near-tag FAR_2D forward fallback"

if [ ! -f "$STATE_FILE" ]; then
  echo "[ERROR] missing $STATE_FILE"
  exit 1
fi

cd "$STATE_DIR"

BACKUP="main_state_target3d_backup_before_far2d_slow_$(date +%Y%m%d_%H%M%S).py"
cp main_state_target3d.py "$BACKUP"
echo "[OK] backup: $STATE_DIR/$BACKUP"

python3 - <<'PY'
from pathlib import Path

p = Path("main_state_target3d.py")
s = p.read_text()

old = "return 'FORWARD_STEP', err_px, 'FAR_2D_FORWARD_WIDE_CENTER'"
new = "return 'FORWARD_SLOW', err_px, 'FAR_2D_FORWARD_WIDE_CENTER_SLOW'"

if new in s:
    print("[OK] already patched: FAR_2D uses FORWARD_SLOW")
elif old in s:
    s = s.replace(old, new)
    p.write_text(s)
    print("[OK] patched: FAR_2D FORWARD_STEP -> FORWARD_SLOW")
else:
    raise SystemExit("[ERROR] target line not found; file may differ")
PY

python3 -m py_compile main_state_target3d.py
echo "[OK] py_compile passed"

echo "[CHECK] related lines:"
grep -n "FAR_2D_FORWARD_WIDE_CENTER\|FORWARD_SLOW\|FORWARD_STEP" main_state_target3d.py | head -80

echo "[STEP] restart target3d closed loop"
cd "$SCRIPT_DIR"
tmux kill-session -t target3d_test 2>/dev/null || true
bash start_target3d_closed_loop_tmux.sh

echo "[DONE] near-tag forward fallback patched and closed loop restarted"
