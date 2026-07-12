#!/usr/bin/env bash
set -euo pipefail

STATE_FILE="/home/sunrise/project/state_machine/main_state_target3d.py"

echo "[CHECK] FAR_2D / 3D navigation logic"

if [ ! -f "$STATE_FILE" ]; then
  echo "[ERROR] missing $STATE_FILE"
  exit 1
fi

echo
echo "========== 1. FAR_2D parameters =========="
grep -n "far_2d_center_x_px\|far_2d_deadband_px\|far_2d_cmd_interval\|detection2d_timeout" "$STATE_FILE" || true

echo
echo "========== 2. decide_far_2d_cmd =========="
grep -n "def decide_far_2d_cmd" "$STATE_FILE" || true
START=$(grep -n "def decide_far_2d_cmd" "$STATE_FILE" | head -1 | cut -d: -f1 || true)
if [ -n "${START:-}" ]; then
  END=$((START + 25))
  nl -ba "$STATE_FILE" | sed -n "${START},${END}p"
fi

echo
echo "========== 3. handle_far_2d_guidance =========="
grep -n "def handle_far_2d_guidance" "$STATE_FILE" || true
START=$(grep -n "def handle_far_2d_guidance" "$STATE_FILE" | head -1 | cut -d: -f1 || true)
if [ -n "${START:-}" ]; then
  END=$((START + 40))
  nl -ba "$STATE_FILE" | sed -n "${START},${END}p"
fi

echo
echo "========== 4. FAR_2D call sites =========="
grep -n "handle_far_2d_guidance\|allow_with_target3d=True\|DEPTH_INVALID\|OUT_OF_RANGE" "$STATE_FILE" | head -120 || true

echo
echo "========== 5. Check unexpected patch markers =========="
BAD=0
for PAT in \
  "APPROACH_FAR_USE_2D" \
  "APPROACH_FAR_BAD_X_WAIT_2D" \
  "NEAR_FORWARD_CENTER_TOLERANT_X" \
  "near-center forward slow" \
  "Far departure guard"; do
  if grep -n "$PAT" "$STATE_FILE"; then
    echo "[WARN] found unexpected marker: $PAT"
    BAD=1
  fi
done

echo
if [ "$BAD" -eq 0 ]; then
  echo "[OK] no unexpected far-2d/lateral-jitter patch markers found"
else
  echo "[WARN] unexpected patch markers exist; do not continue testing before rollback"
fi

echo
echo "========== 6. Summary rule expected =========="
echo "Expected original FAR_2D rule:"
echo "  center_x = 640"
echo "  deadband = 260"
echo "  if |u - 640| <= 260: forward command"
echo "  if u - 640 > 0: MICRO_RIGHT"
echo "  if u - 640 < 0: MICRO_LEFT"
echo
echo "Expected takeover condition:"
echo "  FAR_2D only runs when target_3d is not fresh,"
echo "  or when phase is DEPTH_INVALID / OUT_OF_RANGE with allow_with_target3d=True."
