#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import serial

PORT = "/dev/ttyUSB0"
BAUD = 115200

def pose_cmd(s0, s1, s2, s3, s4, s5, t):
    return (
        "{"
        f"#000P{s0:04d}T{t:04d}!"
        f"#001P{s1:04d}T{t:04d}!"
        f"#002P{s2:04d}T{t:04d}!"
        f"#003P{s3:04d}T{t:04d}!"
        f"#004P{s4:04d}T{t:04d}!"
        f"#005P{s5:04d}T{t:04d}!"
        "}"
    )

def send(ser, name, cmd, wait_s):
    print(f"[SEND] {name}")
    print(cmd)
    ser.write(cmd.encode("utf-8"))
    ser.flush()
    time.sleep(wait_s)
    print(f"[DONE] {name}")

def main():
    print("ARM_PLACE_AFTER_RETURN_AUTO_V1_START")

    ser = serial.Serial(PORT, BAUD, timeout=0.2)
    time.sleep(0.5)

    try:
        send(ser, "STOP_OLD_ACTION", "$DST!", 0.5)

        send(
            ser,
            "STOW_WITH_OBJECT",
            pose_cmd(1300, 1800, 1200, 1800, 1500, 1600, 2500),
            3.0,
        )

        send(
            ser,
            "PLACE_PATH_S2_FIRST",
            pose_cmd(1300, 1800, 1704, 1800, 1500, 1600, 2000),
            2.5,
        )

        send(
            ser,
            "PLACE_APPROACH",
            pose_cmd(1300, 685, 1704, 961, 1350, 1600, 2500),
            3.0,
        )

        send(
            ser,
            "PLACE_DOWN",
            pose_cmd(1300, 585, 1764, 1081, 1350, 1600, 1800),
            2.3,
        )

        send(
            ser,
            "RELEASE_OPEN",
            pose_cmd(1300, 585, 1764, 1081, 1350, 1300, 1000),
            1.5,
        )

        send(
            ser,
            "PLACE_LIFT",
            pose_cmd(1300, 685, 1704, 961, 1350, 1300, 1800),
            2.3,
        )

        send(
            ser,
            "STOW_EMPTY",
            pose_cmd(1300, 1800, 1200, 1800, 1500, 1300, 3000),
            3.5,
        )

        send(ser, "STOP_END", "$DST!", 0.3)

        print("ARM_PLACE_AFTER_RETURN_AUTO_RESULT OK")
        print("ARM_PLACE_AFTER_RETURN_AUTO_V1_END")

    except Exception as e:
        print("ARM_PLACE_AFTER_RETURN_AUTO_RESULT FAIL", repr(e))
        try:
            ser.write(b"$DST!")
            ser.flush()
        except Exception:
            pass
        raise

    finally:
        ser.close()

if __name__ == "__main__":
    main()
