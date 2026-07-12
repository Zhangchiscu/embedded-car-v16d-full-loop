#!/usr/bin/env python3
import argparse
import re
import sys
import time
import statistics
import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sample-s", type=float, default=8.0)
    args = ap.parse_args()

    pattern = re.compile(
        r"CALIB_UV.*?u=(?P<u>-?\d+).*?v=(?P<v>-?\d+).*?w=(?P<w>-?\d+).*?h=(?P<h>-?\d+).*?pixels=(?P<pixels>-?\d+)"
    )

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except Exception as e:
        print("ERROR_OPEN_SERIAL:", repr(e))
        return 11

    samples = []
    buf = ""

    try:
        time.sleep(0.4)
        ser.write(b"\x03")
        ser.flush()
        time.sleep(0.3)
        ser.write(b"\x03")
        ser.flush()
        time.sleep(0.5)
        ser.reset_input_buffer()

        cmd = 'exec(open("calib_uv_only.py").read())\r\n'
        ser.write(cmd.encode("utf-8"))
        ser.flush()

        print("========== OPENMV_CALIB_UV_START ==========")
        print(cmd.strip())

        t0 = time.monotonic()
        while time.monotonic() - t0 < args.sample_s:
            chunk = ser.read(512)
            if not chunk:
                continue

            text = chunk.decode("utf-8", errors="ignore")
            sys.stdout.write(text)
            sys.stdout.flush()
            buf += text

            for line in text.splitlines():
                m = pattern.search(line)
                if m:
                    item = {k: int(v) for k, v in m.groupdict().items()}
                    samples.append(item)

        ser.write(b"\x03")
        ser.flush()
        time.sleep(0.3)
        ser.write(b"\x03")
        ser.flush()

    finally:
        ser.close()

    print("\n========== OPENMV_CALIB_UV_SUMMARY ==========")

    if not samples:
        print("CALIB_DECISION=NO_BLUE_OR_NO_CALIB_UV")
        return 20

    us = [x["u"] for x in samples]
    vs = [x["v"] for x in samples]
    ws = [x["w"] for x in samples]
    hs = [x["h"] for x in samples]
    ps = [x["pixels"] for x in samples]

    last = samples[-1]
    med_u = statistics.median(us)
    med_v = statistics.median(vs)
    med_w = statistics.median(ws)
    med_h = statistics.median(hs)
    med_p = statistics.median(ps)

    print(f"count={len(samples)}")
    print(f"last_u={last['u']} last_v={last['v']} last_w={last['w']} last_h={last['h']} last_pixels={last['pixels']}")
    print(f"median_u={med_u} median_v={med_v} median_w={med_w} median_h={med_h} median_pixels={med_p}")

    ok_u = 59 <= med_u <= 124
    ok_v = 55 <= med_v <= 60

    if ok_u and ok_v:
        print("CALIB_DECISION=OK_TO_GRASP")
        return 0

    if 65 <= med_v <= 75:
        print("CALIB_DECISION=V_TOO_LARGE_NEAR_69_DO_NOT_GRASP")
        return 31

    if med_v <= 45:
        print("CALIB_DECISION=V_TOO_SMALL_NEAR_35_DO_NOT_GRASP")
        return 32

    print("CALIB_DECISION=OUT_OF_RECOMMENDED_RANGE_DO_NOT_GRASP")
    return 33


if __name__ == "__main__":
    sys.exit(main())
