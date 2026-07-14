#!/usr/bin/env bash
set -Eeuo pipefail

PROJECT="${PROJECT:-/home/sunrise/project}"
CHASSIS_DIR="$PROJECT/control/chassis"
STATE_FILE="$PROJECT/state_machine/main_state_target3d.py"
SRC_DIR="$(cd "$(dirname "$0")" && pwd)"
TS="$(date +%Y%m%d_%H%M%S)"
BACKUP="$PROJECT/backups/NAV_GRASP_ROS_V2_BEFORE_$TS"

mkdir -p "$BACKUP/control/chassis" "$BACKUP/state_machine"

cp -a "$CHASSIS_DIR/chassis_action_node_SH.py" \
  "$BACKUP/control/chassis/"
cp -a "$STATE_FILE" \
  "$BACKUP/state_machine/"

cp -a "$SRC_DIR/chassis_action_node_SH_ROS_GRASP.py" \
  "$CHASSIS_DIR/chassis_action_node_SH.py"
cp -a "$SRC_DIR/waitconfirm_grasp_return_node_v2.py" \
  "$CHASSIS_DIR/waitconfirm_grasp_return_node_v2.py"

chmod +x \
  "$CHASSIS_DIR/chassis_action_node_SH.py" \
  "$CHASSIS_DIR/waitconfirm_grasp_return_node_v2.py"

# 精确关闭 WAIT_CONFIRM 的300秒超时：
# wait_timeout <= 0 表示永久等待，直到 /delivery_done 或人工干预。
python3 - "$STATE_FILE" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")

old_timeout = "        self.wait_timeout = 300.0\n"
new_timeout = (
    "        # WAIT_CONFIRM 不设自动超时。<=0 表示永久等待抓取结果。\\n"
    "        self.wait_timeout = 0.0\\n"
)
if old_timeout in text:
    text = text.replace(old_timeout, new_timeout, 1)
elif "self.wait_timeout = 0.0" not in text:
    raise SystemExit("ERROR: cannot find wait_timeout assignment")

old_block = """            if self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
"""
new_block = """            if self.wait_timeout > 0.0 and self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.reset_pulse_wait()
                    self.arrived_ok_count = 0
                    self.get_logger().warn('WAIT_CONFIRM timeout. STATE=SAFE_STOP')
"""
if old_block in text:
    text = text.replace(old_block, new_block, 1)
elif "if self.wait_timeout > 0.0 and self.wait_start_time is not None:" not in text:
    raise SystemExit("ERROR: cannot find WAIT_CONFIRM timeout block")

path.write_text(text, encoding="utf-8")
print(f"[OK] patched WAIT_CONFIRM no-timeout: {path}")
PY

python3 -m py_compile \
  "$CHASSIS_DIR/chassis_action_node_SH.py" \
  "$CHASSIS_DIR/waitconfirm_grasp_return_node_v2.py" \
  "$STATE_FILE"

echo
echo "INSTALL PASS"
echo "Backup: $BACKUP"
echo
echo "Installed:"
ls -lh \
  "$CHASSIS_DIR/chassis_action_node_SH.py" \
  "$CHASSIS_DIR/waitconfirm_grasp_return_node_v2.py" \
  "$STATE_FILE"
