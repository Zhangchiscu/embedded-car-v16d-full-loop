#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

echo "========== V3 RGBD_PAIR HEALTH CHECK =========="

python3 - <<'PY'
import time, json, collections, sys
import rclpy

from sensor_msgs.msg import Image, CameraInfo
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String, Int32
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

qos_rel = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10
)

qos_best = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10
)

cnt = collections.Counter()
ids = []
last_status = None
last_target = None
last_stationary = None

def cb(name):
    def f(msg):
        cnt[name] += 1
    return f

def cb_status(msg):
    global last_status
    cnt["rgbd_status"] += 1
    last_status = msg.data

def cb_stationary(msg):
    global last_stationary
    cnt["stationary"] += 1
    try:
        last_stationary = json.loads(msg.data)
    except Exception:
        last_stationary = {"raw": msg.data}

def cb_det(msg):
    cnt["detections_msg"] += 1
    cnt["detections_total"] += len(msg.detections)
    for d in msg.detections:
        try:
            ids.append(d.id)
        except Exception:
            ids.append("UNKNOWN")

def cb_target(msg):
    global last_target
    cnt["target3d"] += 1
    try:
        d = json.loads(msg.data)
        if d.get("id") == 2:
            cnt["target3d_id2"] += 1
            if d.get("control_usable") is True and d.get("control_reason") == "stable":
                cnt["target3d_id2_stable"] += 1
            last_target = d
    except Exception:
        pass

rclpy.init()
node = rclpy.create_node("v3_rgbd_pair_health_check")

node.create_subscription(Image, "/camera/color/image_raw", cb("raw_color"), qos_rel)
node.create_subscription(Image, "/camera/depth/image_raw", cb("raw_depth"), qos_rel)

node.create_subscription(Image, "/camera/rgbd_pair/color/image_raw", cb("pair_color"), qos_best)
node.create_subscription(CameraInfo, "/camera/rgbd_pair/color/camera_info", cb("pair_info"), qos_best)
node.create_subscription(Image, "/camera/rgbd_pair/depth/image_raw", cb("pair_depth"), qos_best)
node.create_subscription(String, "/camera/rgbd_pair/status", cb_status, qos_rel)

node.create_subscription(AprilTagDetectionArray, "/detections", cb_det, qos_rel)
node.create_subscription(String, "/camera_stationary", cb_stationary, qos_rel)
node.create_subscription(String, "/target_3d", cb_target, qos_rel)

pub = node.create_publisher(Int32, "/target_3d_target_id", 10)
msg = Int32()
msg.data = 2

t0 = time.time()
while time.time() - t0 < 15:
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.1)

node.destroy_node()
rclpy.shutdown()

for k in [
    "raw_color",
    "raw_depth",
    "pair_color",
    "pair_info",
    "pair_depth",
    "rgbd_status",
    "detections_msg",
    "detections_total",
    "stationary",
    "target3d",
    "target3d_id2",
    "target3d_id2_stable",
]:
    print(k + "_count =", cnt[k])

print("last_detection_ids =", ids[-10:])
print("last_rgbd_status =", last_status)
print("last_stationary =", last_stationary)

if last_target:
    print("========== LAST TARGET ID2 ==========")
    for k in [
        "control_usable",
        "control_reason",
        "x_body",
        "stable_x_body",
        "z",
        "stable_z",
        "lateral_stage_by_x",
        "distance_stage_by_z",
        "lateral_control_zone_by_xz",
        "rgb_depth_dt_s",
        "depth_width",
        "depth_height",
        "depth_frame_id",
        "camera_info_frame_id",
        "imu_stationary",
        "imu_msg_age_s",
    ]:
        print(k, "=", last_target.get(k))

ok = True
reason = []

if cnt["raw_color"] == 0 or cnt["raw_depth"] == 0:
    ok = False
    reason.append("RAW_CAMERA_BAD")

if cnt["pair_color"] == 0 or cnt["pair_info"] == 0 or cnt["pair_depth"] == 0:
    ok = False
    reason.append("RGBD_PAIR_BAD")

if cnt["rgbd_status"] == 0:
    ok = False
    reason.append("NO_RGBD_PAIR_STATUS")

if cnt["detections_total"] == 0:
    ok = False
    reason.append("NO_APRILTAG_DETECTION")

if not last_stationary or last_stationary.get("stationary") is not True:
    ok = False
    reason.append("IMU_NOT_STATIONARY")

if cnt["target3d_id2_stable"] == 0:
    ok = False
    reason.append("TARGET3D_NOT_STABLE")

if last_target:
    if last_target.get("depth_width") != 1280 or last_target.get("depth_height") != 720:
        ok = False
        reason.append("DEPTH_NOT_1280x720")
    if last_target.get("depth_frame_id") != "camera_color_optical_frame":
        ok = False
        reason.append("DEPTH_NOT_COLOR_FRAME")
    if last_target.get("imu_stationary") is not True:
        ok = False
        reason.append("TARGET3D_IMU_FALSE")
else:
    ok = False
    reason.append("NO_TARGET3D_ID2")

print("========== DIAG ==========")
if ok:
    print("PASS_V3_RGBD_PAIR_TARGET3D_STABLE")
    sys.exit(0)
else:
    print("FAIL:", ",".join(reason))
    sys.exit(2)
PY
