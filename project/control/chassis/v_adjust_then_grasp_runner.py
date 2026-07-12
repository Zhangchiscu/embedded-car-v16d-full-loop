#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
RDK side runner:
1. Ask OpenMV to enter observe pose.
2. Read u/v from calib_uv_only.py.
3. Adjust chassis forward/backward until v is in target range.
4. Run OpenMV full grasp program.

Important:
- Do NOT manually send arm observe pose from RDK here.
- OpenMV controls arm pose through car_observe_only_from_main.py and car_blue_grasp_full_vcomp_once.py.
"""

import glob
import re
import time
import serial

from micro_motion_module_SH import micro_forward, micro_backward, stop_all

BAUD = 115200

V_LOW = 57
V_HIGH = 64

# Verified chassis v adjustment parameters
SPEED = 60
FWD_TIME = 0.04
BACK_TIME = 0.04

MAX_V_ADJUST_STEPS = 3

UV_RE = re.compile(
    r"CALIB_UV\s+u=(\d+)\s+v=(\d+)\s+w=(\d+)\s+h=(\d+)\s+pixels=(\d+)"
)


def find_openmv_port():
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if not ports:
        raise RuntimeError("No /dev/ttyACM* found. OpenMV is not connected.")
    return ports[0]


def open_openmv():
    port = find_openmv_port()
    print(f"[RDK] OpenMV port = {port}")
    ser = serial.Serial(port, BAUD, timeout=0.2)
    time.sleep(0.8)
    return ser


def stop_openmv_script(ser):
    ser.write(b"\x03")
    ser.flush()
    time.sleep(0.4)
    try:
        ser.reset_input_buffer()
    except Exception:
        pass


def send_repl_line(ser, line):
    print(f"[RDK->OpenMV] {line}")
    ser.write((line + "\r\n").encode("utf-8"))
    ser.flush()


def read_until(ser, keywords, timeout=20):
    t0 = time.time()
    keywords = list(keywords)

    while time.time() - t0 < timeout:
        raw = ser.readline()
        if not raw:
            continue

        line = raw.decode("utf-8", errors="ignore").strip()
        if line:
            print(line)

        for k in keywords:
            if k in line:
                return True

    return False


def run_observe_only(ser):
    print("\n========== STEP A: OBSERVE ONLY ==========")
    stop_openmv_script(ser)
    send_repl_line(ser, 'exec(open("car_observe_only_from_main.py").read())')

    ok = read_until(
        ser,
        keywords=[
            "NOW_AT_OBSERVE_POSE",
            "CAR_OBSERVE_ONLY_FROM_MAIN_DONE",
        ],
        timeout=20,
    )

    if not ok:
        raise RuntimeError("Observe-only script did not finish correctly.")

    print("[RDK] Observe pose ready.")


def read_uv_once(ser):
    print("\n========== READ UV ONCE ==========")
    stop_openmv_script(ser)
    send_repl_line(ser, 'exec(open("calib_uv_only.py").read())')

    t0 = time.time()
    uv = None

    while time.time() - t0 < 6:
        raw = ser.readline()
        if not raw:
            continue

        line = raw.decode("utf-8", errors="ignore").strip()
        if line:
            print(line)

        m = UV_RE.search(line)
        if m:
            u, v, w, h, pixels = map(int, m.groups())
            uv = {
                "u": u,
                "v": v,
                "w": w,
                "h": h,
                "pixels": pixels,
            }
            break

    stop_openmv_script(ser)

    if uv is None:
        raise RuntimeError("Failed to read CALIB_UV line from OpenMV.")

    print(f"[RDK] UV = {uv}")
    return uv


def adjust_v_by_chassis(ser):
    print("\n========== STEP B: V ADJUST BY CHASSIS ==========")

    for step in range(1, MAX_V_ADJUST_STEPS + 1):
        uv = read_uv_once(ser)
        v = uv["v"]

        if V_LOW <= v <= V_HIGH:
            print(f"[RDK] v={v} is in target range [{V_LOW}, {V_HIGH}].")
            return uv

        if v < V_LOW:
            print(f"[RDK] v={v} < {V_LOW}. Chassis tiny forward.")
            micro_forward(right_speed=SPEED, left_speed=SPEED, duration=FWD_TIME)
            time.sleep(0.3)
            stop_all()
            time.sleep(0.3)

        elif v > V_HIGH:
            print(f"[RDK] v={v} > {V_HIGH}. Chassis tiny backward.")
            micro_backward(right_speed=SPEED, left_speed=SPEED, duration=BACK_TIME)
            time.sleep(0.3)
            stop_all()
            time.sleep(0.3)

    uv = read_uv_once(ser)
    v = uv["v"]

    if not (V_LOW <= v <= V_HIGH):
        raise RuntimeError(
            f"V adjust failed after {MAX_V_ADJUST_STEPS} steps. Current v={v}."
        )

    return uv


def run_full_grasp(ser):
    print("\n========== STEP C: FULL GRASP ==========")
    stop_openmv_script(ser)
    send_repl_line(ser, 'exec(open("car_blue_grasp_full_vcomp_once.py").read())')

    ok = read_until(
        ser,
        keywords=[
            "CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END",
            "CAR_BLUE_GRASP_FULL_VCOMP_RESULT",
        ],
        timeout=70,
    )

    if not ok:
        raise RuntimeError("Full grasp program did not finish in time.")

    print("[RDK] Full grasp run finished.")


def main():
    ser = open_openmv()

    try:
        run_observe_only(ser)
        uv = adjust_v_by_chassis(ser)

        print("\n========== V ADJUST FINAL ==========")
        print(f"[RDK] final pre-grasp uv = {uv}")

        run_full_grasp(ser)

    finally:
        try:
            stop_all()
        except Exception:
            pass
        ser.close()
        print("[RDK] runner end.")


if __name__ == "__main__":
    main()
