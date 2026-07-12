# car_blue_grasp_full_vcomp_once.py
# KM1 arm on car: one full blue-block grasp test with v compensation.
# Flow:
# STOW_BEFORE_PICK
# -> CAR_SCAN_POSE_HIGH
# -> scan/align S0
# -> choose grasp pose by final_v
# -> APPROACH
# -> DOWN
# -> CLOSE
# -> LIFT
# -> DIRECT_STOW_AFTER_PICK_WITH_OBJECT

import sensor, image, time
from pyb import UART

print("CAR_BLUE_GRASP_FULL_VCOMP_ONCE_START")

uart = UART(3, 115200, timeout_char=1000)

def send_cmd(cmd, wait_ms=1000, tag=""):
    if tag:
        print(tag, cmd)
    else:
        print("SEND", cmd)
    uart.write(cmd + "\r\n")
    time.sleep_ms(wait_ms)

def pose_cmd(s0, s1, s2, s3, s4, s5, t):
    return "{#000P%04dT%04d!#001P%04dT%04d!#002P%04dT%04d!#003P%04dT%04d!#004P%04dT%04d!#005P%04dT%04d!}" % (
        s0, t, s1, t, s2, t, s3, t, s4, t, s5, t
    )

def stop_arm(wait_ms=300):
    send_cmd("$DST!", wait_ms, "STOP")

# -----------------------------
# Fixed poses
# -----------------------------
STOW_BEFORE_PICK = (1300, 1800, 1200, 1800, 1500, 1300)
STOW_AFTER_PICK_WITH_OBJECT = (1300, 1800, 1200, 1800, 1500, 1600)

# High scan pose
SCAN_S1 = 900
SCAN_S2 = 2144
SCAN_S3 = 961
SCAN_S4 = 1350
SCAN_S5 = 1300

SCAN_S0_MIN = 1000
SCAN_S0_MAX = 1600
SCAN_STEP = 20
S0_START = 1300

SCAN_LIST = [1300, 1270, 1240, 1210, 1180, 1150, 1120, 1090, 1060, 1030, 1000]

TARGET_U = 80
TOL_U = 5
READY_COUNT_NEED = 3

OPEN_S5 = 1300
CLOSE_S5 = 1600

# -----------------------------
# Grasp parameter sets
# -----------------------------
# Normal v range: calibrated around v≈78~86
NORMAL_APPROACH = {
    "s1": 685,
    "s2": 1804,
    "s3": 961,
    "s4": 1350,
}
NORMAL_DOWN = {
    "s1": 635,
    "s2": 1779,
    "s3": 961,
    "s4": 1350,
}
NORMAL_LIFT = {
    "s1": 685,
    "s2": 1804,
    "s3": 961,
    "s4": 1350,
}

# Small-v range: calibrated around v≈59
V59_APPROACH = {
    "s1": 685,
    "s2": 1704,
    "s3": 961,
    "s4": 1350,
}
V59_DOWN = {
    "s1": 585,
    "s2": 1764,
    "s3": 1081,
    "s4": 1350,
}
V59_LIFT = {
    "s1": 685,
    "s2": 1704,
    "s3": 961,
    "s4": 1350,
}

def choose_grasp_params(v):
    # 当前只开放两个已经实测过的 v 档。
    # 未标定区间直接退出，避免撞物块。
    if v <= 68:
        print("V_BRANCH V_SMALL calibrated around v=59")
        return V59_APPROACH, V59_DOWN, V59_LIFT

    if 75 <= v <= 90:
        print("V_BRANCH NORMAL calibrated around v=78~86")
        return NORMAL_APPROACH, NORMAL_DOWN, NORMAL_LIFT

    print("V_BRANCH FAIL_UNCALIBRATED v=%d" % v)
    return None, None, None

# -----------------------------
# Vision
# -----------------------------
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)   # 160 x 120
sensor.skip_frames(time=1000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

clock = time.clock()
print("SENSOR_READY")

# Same wide threshold family used in previous successful tests.
BLUE_WIDE = (0, 100, -20, 40, -128, -10)

def clamp(x, lo, hi):
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x

def valid_blue_blob(b):
    w = b.w()
    h = b.h()
    p = b.pixels()

    # 标准观察姿态下，正常蓝色块大约：
    # w≈40~45, h≈40~45, pixels≈1400~1500
    # 这里放宽范围，但过滤异常大区域。
    if w < 25 or w > 80:
        return False
    if h < 25 or h > 80:
        return False
    if p < 600 or p > 2800:
        return False

    # 排除明显长条形或合并异常区域
    if w > h * 2:
        return False
    if h > w * 2:
        return False

    return True

def find_blue_blob():
    img = sensor.snapshot()
    blobs = img.find_blobs([BLUE_WIDE], pixels_threshold=50, area_threshold=50, merge=False)

    if not blobs:
        return None

    best = None
    best_score = -999999

    for b in blobs:
        if not valid_blue_blob(b):
            continue

        # 不再无条件取最大，而是优先选择接近正常蓝色块面积的区域
        score = 3000 - abs(b.pixels() - 1500)

        if score > best_score:
            best_score = score
            best = b

    if best is None:
        biggest = None
        for b in blobs:
            if biggest is None or b.pixels() > biggest.pixels():
                biggest = b

        if biggest:
            print("BLOB_REJECT_ALL biggest u=%d v=%d w=%d h=%d pixels=%d" % (
                biggest.cx(), biggest.cy(), biggest.w(), biggest.h(), biggest.pixels()
            ))

        return None

    return best

def print_blob(prefix, s0, b):
    print("%s S0=%d u=%d v=%d w=%d h=%d pixels=%d" % (
        prefix, s0, b.cx(), b.cy(), b.w(), b.h(), b.pixels()
    ))

def move_scan_pose(s0, t=800):
    cmd = pose_cmd(s0, SCAN_S1, SCAN_S2, SCAN_S3, SCAN_S4, SCAN_S5, t)
    send_cmd(cmd, t + 300, "MOVE_SCAN_POSE")

def scan_find_target():
    print("SCAN_START")

    for s0 in SCAN_LIST:
        move_scan_pose(s0, 800)

        found = None
        for _ in range(5):
            clock.tick()
            b = find_blue_blob()
            if b:
                found = b
                break
            time.sleep_ms(80)

        if found:
            print_blob("SCAN_FOUND", s0, found)
            return s0, found

        print("SCAN_NOT_FOUND S0=%d" % s0)

    print("SCAN_FAIL_TARGET_NOT_FOUND")
    return None, None

def align_s0(start_s0):
    print("ALIGN_START START_S0=%d" % start_s0)

    s0 = start_s0
    ready_count = 0

    # 原来只有 20 次，容易因为无效帧/运动抖动提前失败。
    # 改为 60 次，让 S0 有足够时间完成对准。
    for _ in range(60):
        b = find_blue_blob()

        if not b:
            print("ALIGN_NO_VALID_BLOB")
            ready_count = 0
            time.sleep_ms(120)
            continue

        print_blob("ALIGN_FRAME", s0, b)

        u = b.cx()

        if abs(u - TARGET_U) <= TOL_U:
            ready_count += 1
            print("ALIGN_READY_COUNT", ready_count)

            if ready_count >= READY_COUNT_NEED:
                print("ALIGN_DONE S0=%d u=%d v=%d" % (s0, b.cx(), b.cy()))
                return s0, b

            time.sleep_ms(120)
            continue

        ready_count = 0

        if u < TARGET_U - TOL_U:
            if s0 >= SCAN_S0_MAX:
                print("ALIGN_FAIL_AT_MAX S0=%d u=%d target=%d" % (s0, u, TARGET_U))
                return None, None
            s0 += SCAN_STEP
            print("ALIGN_MOVE S0_INCREASE NEXT_S0=%d target=%d" % (s0, TARGET_U))

        elif u > TARGET_U + TOL_U:
            if s0 <= SCAN_S0_MIN:
                print("ALIGN_FAIL_AT_MIN S0=%d u=%d target=%d" % (s0, u, TARGET_U))
                return None, None
            s0 -= SCAN_STEP
            print("ALIGN_MOVE S0_DECREASE NEXT_S0=%d target=%d" % (s0, TARGET_U))

        s0 = clamp(s0, SCAN_S0_MIN, SCAN_S0_MAX)
        move_scan_pose(s0, 700)

        # 移动后丢弃几帧，避免刚运动完的画面抖动/合并区域影响识别。
        for _ in range(3):
            sensor.snapshot()
            time.sleep_ms(80)

    print("ALIGN_FAIL")
    return None, None

def send_approach_path(final_s0, approach):
    # 安全路径：先动 S2，再动 S1。不要反过来。
    send_cmd(
        pose_cmd(final_s0, SCAN_S1, approach["s2"], approach["s3"], approach["s4"], OPEN_S5, 1500),
        1800,
        "STEP_APPROACH_PATH_S2_FIRST"
    )

    send_cmd(
        pose_cmd(final_s0, approach["s1"], approach["s2"], approach["s3"], approach["s4"], OPEN_S5, 1500),
        1800,
        "STEP_CAR_CENTER_APPROACH"
    )

def send_down(final_s0, down):
    send_cmd(
        pose_cmd(final_s0, down["s1"], down["s2"], down["s3"], down["s4"], OPEN_S5, 1400),
        1700,
        "STEP_CAR_CENTER_DOWN"
    )

def send_close(final_s0, down):
    send_cmd(
        pose_cmd(final_s0, down["s1"], down["s2"], down["s3"], down["s4"], CLOSE_S5, 1000),
        1300,
        "STEP_CLOSE"
    )

def send_lift(final_s0, down, lift):
    # 从 DOWN 到 LIFT 按安全顺序分步：
    # 先抬 S1，再恢复 S2，再恢复 S3。
    # 这条路径适配 normal 和 v59 两档。
    send_cmd(
        pose_cmd(final_s0, lift["s1"], down["s2"], down["s3"], down["s4"], CLOSE_S5, 1200),
        1500,
        "STEP_LIFT_S1_FIRST"
    )

    send_cmd(
        pose_cmd(final_s0, lift["s1"], lift["s2"], down["s3"], lift["s4"], CLOSE_S5, 1200),
        1500,
        "STEP_LIFT_S2_SECOND"
    )

    send_cmd(
        pose_cmd(final_s0, lift["s1"], lift["s2"], lift["s3"], lift["s4"], CLOSE_S5, 1200),
        1500,
        "STEP_CAR_CENTER_LIFT"
    )

# -----------------------------
# Main
# -----------------------------
stop_arm(300)

send_cmd(pose_cmd(*STOW_BEFORE_PICK, 2500), 3000, "STEP_1_STOW_BEFORE_PICK")

send_cmd(
    pose_cmd(S0_START, SCAN_S1, SCAN_S2, SCAN_S3, SCAN_S4, SCAN_S5, 3000),
    3500,
    "STEP_2_CAR_SCAN_POSE_HIGH"
)

s0_found, blob = scan_find_target()
if s0_found is None:
    print("CAR_BLUE_GRASP_FULL_VCOMP_RESULT FAIL_SCAN")
    stop_arm(300)
    print("CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END")
    raise SystemExit

final_s0, blob = align_s0(s0_found)
if final_s0 is None:
    print("CAR_BLUE_GRASP_FULL_VCOMP_RESULT FAIL_ALIGN")
    stop_arm(300)
    print("CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END")
    raise SystemExit

final_u = blob.cx()
final_v = blob.cy()
print("FINAL_S0", final_s0)
print("FINAL_U", final_u)
print("FINAL_V", final_v)

approach, down, lift = choose_grasp_params(final_v)

if approach is None:
    print("CAR_BLUE_GRASP_FULL_VCOMP_RESULT FAIL_V_UNCALIBRATED")
    stop_arm(300)
    print("CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END")
    raise SystemExit

send_approach_path(final_s0, approach)
send_down(final_s0, down)
send_close(final_s0, down)
send_lift(final_s0, down, lift)

# 夹持成功后直接回收纳，不再回观察状态。
send_cmd(
    pose_cmd(*STOW_AFTER_PICK_WITH_OBJECT, 3000),
    3500,
    "STEP_DIRECT_STOW_AFTER_PICK_WITH_OBJECT"
)

stop_arm(300)

print("CAR_BLUE_GRASP_FULL_VCOMP_RESULT OK")
print("CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END")
