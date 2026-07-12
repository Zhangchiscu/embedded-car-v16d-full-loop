#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
RDK side runner v2:
1. Ask OpenMV to enter observe pose.
2. Read u/v from calib_uv_only.py.
3. Adjust chassis forward/backward until v is in target range.
4. Run OpenMV full grasp program.

v2 修正：
- observe-only 不再依赖串口关键词判断，固定等待观察姿态动作完成。
- 读取 UV 使用原始串口缓冲区解析，避免 readline 丢碎片。
"""

import glob
import re
import time
import serial

from micro_motion_module_SH import micro_forward, micro_backward, stop_all

BAUD = 115200

V_LOW = 57
V_HIGH = 64

SPEED = 60
FWD_TIME = 0.04
BACK_TIME = 0.04

MAX_V_ADJUST_STEPS = 20

UV_RE = re.compile(
    r"CALIB_UV\s+u=\s*(\d+)\s+v=\s*(\d+)\s+w=\s*(\d+)\s+h=\s*(\d+)\s+pixels=\s*(\d+)"
)


def find_openmv_port():
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if not ports:
        raise RuntimeError("No /dev/ttyACM* found. OpenMV is not connected.")
    return ports[0]


def open_openmv():
    port = find_openmv_port()
    print(f"[RDK] OpenMV port = {port}")
    ser = serial.Serial(port, BAUD, timeout=0.1)
    time.sleep(1.0)
    return ser


def drain(ser, seconds=0.5):
    t0 = time.time()
    while time.time() - t0 < seconds:
        n = ser.in_waiting
        if n:
            data = ser.read(n)
            text = data.decode("utf-8", errors="ignore")
            if text.strip():
                print(text, end="")
        time.sleep(0.03)


def stop_openmv_script(ser):
    ser.write(b"\x03\x03\r\n")
    ser.flush()
    time.sleep(0.6)
    try:
        ser.reset_input_buffer()
    except Exception:
        pass


def send_repl_line(ser, line):
    print(f"\n[RDK->OpenMV] {line}")
    ser.write((line + "\r\n").encode("utf-8"))
    ser.flush()


def stream_for_seconds(ser, seconds):
    t0 = time.time()
    buf = ""
    while time.time() - t0 < seconds:
        n = ser.in_waiting
        if n:
            data = ser.read(n)
            text = data.decode("utf-8", errors="ignore")
            buf += text
            print(text, end="")
        else:
            time.sleep(0.03)
    print("")
    return buf


def run_observe_only(ser):
    print("\n========== STEP A: OBSERVE ONLY ==========")
    stop_openmv_script(ser)
    send_repl_line(ser, 'exec(open("car_observe_only_from_main.py").read())')

    # observe-only 内部动作：
    # stop_arm 0.3s + stow 3.0s + scan pose 3.5s
    # 这里给足 9s，不再依赖串口关键词。
    stream_for_seconds(ser, 9.0)

    print("[RDK] Observe-only wait finished. Assume arm is at observe pose.")


def read_uv_once(ser):
    print("\n========== READ UV ONCE ==========")
    stop_openmv_script(ser)
    send_repl_line(ser, 'exec(open("calib_uv_only.py").read())')

    t0 = time.time()
    buf = ""
    uv = None

    while time.time() - t0 < 8.0:
        n = ser.in_waiting
        if n:
            data = ser.read(n)
            text = data.decode("utf-8", errors="ignore")
            buf += text
            print(text, end="")

            m = UV_RE.search(buf)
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
        else:
            time.sleep(0.03)

    stop_openmv_script(ser)

    if uv is None:
        raise RuntimeError("Failed to read CALIB_UV line from OpenMV.")

    print(f"\n[RDK] UV = {uv}")
    return uv


def adjust_v_by_chassis(ser):
    print("\n========== STEP B: V ADJUST BY CHASSIS ==========")

    for step in range(1, MAX_V_ADJUST_STEPS + 1):
        print(f"\n[RDK] V adjust step {step}/{MAX_V_ADJUST_STEPS}")
        uv = read_uv_once(ser)
        v = uv["v"]

        if V_LOW <= v <= V_HIGH:
            print(f"[RDK] v={v} is in target range [{V_LOW}, {V_HIGH}].")
            return uv

        if v < V_LOW:
            print(f"[RDK] v={v} < {V_LOW}. Chassis tiny forward.")
            micro_forward(right_speed=SPEED, left_speed=SPEED, duration=FWD_TIME)
            time.sleep(0.2)
            stop_all()
            time.sleep(0.3)

        elif v > V_HIGH:
            print(f"[RDK] v={v} > {V_HIGH}. Chassis tiny backward.")
            micro_backward(right_speed=SPEED, left_speed=SPEED, duration=BACK_TIME)
            time.sleep(0.2)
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

    buf = ""
    t0 = time.time()

    while time.time() - t0 < 75.0:
        n = ser.in_waiting
        if n:
            data = ser.read(n)
            text = data.decode("utf-8", errors="ignore")
            buf += text
            print(text, end="")

            if "CAR_BLUE_GRASP_FULL_VCOMP_RESULT" in buf and "CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END" in buf:
                print("\n[RDK] Full grasp program finished.")
                return
        else:
            time.sleep(0.03)

    raise RuntimeError("Full grasp program did not finish in time.")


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
