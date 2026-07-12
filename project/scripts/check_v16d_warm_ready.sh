#!/usr/bin/env bash
set +e

TIMEOUT_S="${WARM_READY_TIMEOUT:-10}"
STRICT_TARGET="${WARM_STRICT_TARGET:-1}"
EXPECT_TARGET_ID="${WARM_TARGET_ID:-2}"

MIN_VALID_RATIO="${MIN_VALID_RATIO:-0.70}"
MAX_RGB_DEPTH_DT="${MAX_RGB_DEPTH_DT:-0.09}"
MAX_STABLE_Z_RANGE="${MAX_STABLE_Z_RANGE:-0.08}"
MAX_STABLE_X_RANGE="${MAX_STABLE_X_RANGE:-0.05}"

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

fail() {
  echo "[FAIL] $*"
  echo "NOT_READY" > /tmp/v16d_vision_mode.txt
  exit 1
}

ok() {
  echo "[OK] $*"
}

warn() {
  echo "[WARN] $*"
}

wait_image_header_once() {
  local topic="$1"
  local label="$2"
  local timeout_s="$3"
  local outfile="/tmp/warm_${label}.txt"

  echo "========== check $label =========="
  timeout "$timeout_s" ros2 topic echo "$topic" --once --field header > "$outfile" 2>/dev/null \
    || fail "$label not alive within ${timeout_s}s: $topic"

  ok "$label alive"
}

echo "========== V16D WARM READY CHECK =========="
echo "[INFO] TIMEOUT_S=$TIMEOUT_S STRICT_TARGET=$STRICT_TARGET EXPECT_TARGET_ID=$EXPECT_TARGET_ID"
echo "[INFO] This script will NOT kill or restart camera/perception."

echo "========== check nodes =========="
ros2 node list > /tmp/warm_nodes.txt 2>/tmp/warm_nodes_err.txt || fail "ros2 node list failed"
grep -q "^/camera/camera$" /tmp/warm_nodes.txt || fail "camera node not found"
grep -q "^/rgbd_pair_gate_node$" /tmp/warm_nodes.txt || fail "rgbd_pair_gate_node not found"
grep -q "^/apriltag$" /tmp/warm_nodes.txt || fail "apriltag node not found"
grep -q "^/target_3d_monitor$" /tmp/warm_nodes.txt || fail "target_3d_monitor node not found"
ok "required perception nodes exist"

wait_image_header_once /camera/color/image_raw RAW_COLOR "$TIMEOUT_S"
wait_image_header_once /camera/depth/image_raw RAW_DEPTH "$TIMEOUT_S"

echo "========== check rgbd_pair status =========="
timeout "$TIMEOUT_S" ros2 topic echo /camera/rgbd_pair/status --once --full-length > /tmp/warm_rgbd_status.txt 2>/dev/null \
  || fail "rgbd_pair status not alive"

grep -q '"ok": true' /tmp/warm_rgbd_status.txt \
  || { cat /tmp/warm_rgbd_status.txt; fail "rgbd_pair status not ok"; }

grep -q '"reason": "paired"' /tmp/warm_rgbd_status.txt \
  || { cat /tmp/warm_rgbd_status.txt; fail "rgbd_pair not paired"; }

ok "rgbd_pair paired"

if [ "$STRICT_TARGET" = "1" ]; then
  echo "========== select target ID${EXPECT_TARGET_ID} =========="
  timeout 3 ros2 topic pub --once /target_3d_target_id std_msgs/msg/Int32 "{data: ${EXPECT_TARGET_ID}}" >/tmp/warm_set_id.txt 2>&1 || true
  sleep 1

  echo "========== check detections =========="
  timeout "$TIMEOUT_S" bash -lc "ros2 topic echo /detections --full-length | grep -m 1 'id: ${EXPECT_TARGET_ID}'" > /tmp/warm_detections.txt 2>/dev/null \
    || fail "no AprilTag ID${EXPECT_TARGET_ID} detection. Put ID${EXPECT_TARGET_ID} in view."

  ok "AprilTag ID${EXPECT_TARGET_ID} detection alive"

  echo "========== classify target_3d mode =========="
  timeout "$TIMEOUT_S" ros2 topic echo /target_3d --once --full-length > /tmp/warm_target3d.txt 2>/dev/null \
    || fail "target_3d not alive"

  python3 - /tmp/warm_target3d.txt "$EXPECT_TARGET_ID" "$MIN_VALID_RATIO" "$MAX_RGB_DEPTH_DT" "$MAX_STABLE_Z_RANGE" "$MAX_STABLE_X_RANGE" <<'PY'
import sys, re, json, math

path = sys.argv[1]
expect_id = int(sys.argv[2])
min_valid_ratio = float(sys.argv[3])
max_rgb_depth_dt = float(sys.argv[4])
max_stable_z_range = float(sys.argv[5])
max_stable_x_range = float(sys.argv[6])

txt = open(path, "r", errors="ignore").read()
m = re.search(r"data:\s*'(.*?)'\s*(?:\n---|$)", txt, re.S)

if not m:
    print("[FAIL] cannot parse /target_3d data")
    print("NOT_READY")
    sys.exit(2)

raw = m.group(1)

try:
    d = json.loads(raw)
except Exception as e:
    print("[FAIL] target_3d JSON parse failed:", e)
    print("NOT_READY")
    sys.exit(2)

def getf(name, default=float("nan")):
    try:
        return float(d.get(name, default))
    except Exception:
        return default

def gets(name, default=""):
    v = d.get(name, default)
    return "" if v is None else str(v)

tid = int(d.get("id", -999999))
target_id = int(d.get("target_id", -999999))
active_target_id = int(d.get("active_target_id", -999999))

valid = bool(d.get("valid", False))
control_usable = bool(d.get("control_usable", False))
control_reason = gets("control_reason")
raw_quality_ok = bool(d.get("raw_quality_ok", False))

z = getf("z")
stable_z = getf("stable_z", z)
x_body = getf("x_body")
stable_x_body = getf("stable_x_body", x_body)
valid_ratio = getf("valid_ratio")
rgb_depth_dt = abs(getf("rgb_depth_dt_s", 999.0))
stable_z_range = abs(getf("stable_z_range_m", 999.0))
stable_x_range = abs(getf("stable_x_range_m", 999.0))
span_x = getf("span_x")
zone = gets("lateral_control_zone_by_xz")
stage = gets("distance_stage_by_z")
hint = gets("lateral_control_hint")
depth_frame = gets("depth_frame_id")
camera_info_frame = gets("camera_info_frame_id")

errors = []

if tid != expect_id:
    errors.append(f"id mismatch: id={tid}, expect={expect_id}")
if target_id != expect_id:
    errors.append(f"target_id mismatch: target_id={target_id}, expect={expect_id}")
if active_target_id != expect_id:
    errors.append(f"active_target_id mismatch: active_target_id={active_target_id}, expect={expect_id}")

if not valid:
    errors.append("valid=false")
if not control_usable:
    errors.append("control_usable=false")
if control_reason != "stable":
    errors.append(f"control_reason={control_reason}, expect stable")
if not raw_quality_ok:
    errors.append("raw_quality_ok=false")

if valid_ratio < min_valid_ratio:
    errors.append(f"valid_ratio too low: {valid_ratio:.3f} < {min_valid_ratio:.3f}")
if rgb_depth_dt > max_rgb_depth_dt:
    errors.append(f"rgb_depth_dt too large: {rgb_depth_dt:.3f}s > {max_rgb_depth_dt:.3f}s")
if stable_z_range > max_stable_z_range:
    errors.append(f"stable_z_range too large: {stable_z_range:.3f}m > {max_stable_z_range:.3f}m")
if stable_x_range > max_stable_x_range:
    errors.append(f"stable_x_range too large: {stable_x_range:.3f}m > {max_stable_x_range:.3f}m")

print("========== target_3d mode summary ==========")
print(f"id={tid}, target_id={target_id}, active_target_id={active_target_id}")
print(f"valid={valid}, control_usable={control_usable}, reason={control_reason}, raw_quality_ok={raw_quality_ok}")
print(f"z={z:.3f}, stable_z={stable_z:.3f}, stable_z_range={stable_z_range:.3f}")
print(f"x_body={x_body:.3f}, stable_x_body={stable_x_body:.3f}, stable_x_range={stable_x_range:.3f}")
print(f"span_x={span_x:.1f}, valid_ratio={valid_ratio:.3f}, rgb_depth_dt={rgb_depth_dt:.3f}")
print(f"stage={stage}, zone={zone}, hint={hint}")
print(f"depth_frame={depth_frame}, camera_info_frame={camera_info_frame}")

# 分类逻辑：
# 1) 远距离 OUT_OF_RANGE/UNKNOWN 时，不强制要求 3D control_usable。
#    FAR_2D 主要依赖 AprilTag 2D 检测和 z_by_span，而不是深度窗口完全稳定。
# 2) 进入 3D 工作区后，才严格要求 control_usable/stable/valid_ratio。
far2d_like = (stage == "OUT_OF_RANGE" or zone == "UNKNOWN")

if far2d_like:
    far2d_errors = []

    if tid != expect_id:
        far2d_errors.append(f"id mismatch: id={tid}, expect={expect_id}")
    if target_id != expect_id:
        far2d_errors.append(f"target_id mismatch: target_id={target_id}, expect={expect_id}")
    if active_target_id != expect_id:
        far2d_errors.append(f"active_target_id mismatch: active_target_id={active_target_id}, expect={expect_id}")

    if not math.isfinite(span_x) or span_x < 8.0:
        far2d_errors.append(f"span_x too small for FAR_2D: {span_x}")
    if not math.isfinite(z) and not math.isfinite(stable_z):
        far2d_errors.append("z/stable_z invalid for FAR_2D")

    # FAR_2D 允许 valid_ratio 偏低，因为远距离 tag 小，深度窗口质量本来较差。
    # 但太低仍提示风险。
    if math.isfinite(valid_ratio) and valid_ratio < 0.45:
        far2d_errors.append(f"valid_ratio extremely low: {valid_ratio:.3f} < 0.45")

    if rgb_depth_dt > max_rgb_depth_dt:
        far2d_errors.append(f"rgb_depth_dt too large: {rgb_depth_dt:.3f}s > {max_rgb_depth_dt:.3f}s")

    if far2d_errors:
        print("========== FAR_2D readiness FAILED ==========")
        for e in far2d_errors:
            print("[FAIL]", e)
        print("NOT_READY")
        sys.exit(2)

    if not control_usable:
        print(f"[WARN] 3D control_usable=false in far range: reason={control_reason}")
    if math.isfinite(valid_ratio) and valid_ratio < min_valid_ratio:
        print(f"[WARN] depth valid_ratio is low for 3D: {valid_ratio:.3f} < {min_valid_ratio:.3f}; FAR_2D still allowed.")

    print("[WARN] 3D target is visible but outside 3D control work zone.")
    print("[WARN] Navigation should use FAR_2D / 2D visual guidance before entering 3D range.")
    print("FAR_2D_REQUIRED")
    sys.exit(10)

if errors:
    print("========== target_3d quality FAILED ==========")
    for e in errors:
        print("[FAIL]", e)
    print("NOT_READY")
    sys.exit(2)

print("[OK] target is inside 3D control work zone.")
print("THREE_D_READY")
sys.exit(0)
PY

  rc=$?

  if [ "$rc" = "0" ]; then
    echo "THREE_D_READY" > /tmp/v16d_vision_mode.txt
    ok "target_3d mode: THREE_D_READY"
  elif [ "$rc" = "10" ]; then
    echo "FAR_2D_REQUIRED" > /tmp/v16d_vision_mode.txt
    warn "target_3d mode: FAR_2D_REQUIRED"
    warn "3D range is out of work zone, but visual target is stable. Use 2D navigation first."
  else
    echo "NOT_READY" > /tmp/v16d_vision_mode.txt
    fail "target_3d not ready"
  fi
else
  echo "VISION_CORE_READY" > /tmp/v16d_vision_mode.txt
fi

echo "========== V16D WARM READY PASS =========="
echo "Vision mode: $(cat /tmp/v16d_vision_mode.txt)"
