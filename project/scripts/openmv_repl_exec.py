#!/usr/bin/env python3
import argparse
import os
import sys
import time
import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--script", default="")
    ap.add_argument("--code", default="")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--success-token", action="append", default=[])
    ap.add_argument("--fail-token", action="append", default=[])
    ap.add_argument("--log", default="")
    ap.add_argument("--tail-after-success", type=float, default=2.0)
    args = ap.parse_args()

    if not args.script and not args.code:
        print("ERROR: need --script or --code")
        return 10

    if args.script:
        cmd = 'exec(open("{}").read())'.format(args.script)
    else:
        cmd = args.code

    success_tokens = args.success_token or ["CAR_BLUE_GRASP_FULL_VCOMP_RESULT OK"]
    fail_tokens = args.fail_token or [
        "FAIL_V_UNCALIBRATED",
        "FAIL_ALIGN",
        "SCAN_FAIL",
        "NO_BLUE",
        "BLOB_REJECT_ALL",
        "RESULT FAIL",
        "Traceback",
        "OSError",
    ]

    log_f = None
    if args.log:
        os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
        log_f = open(args.log, "w", encoding="utf-8", errors="ignore")

    def write_log(s):
        sys.stdout.write(s)
        sys.stdout.flush()
        if log_f:
            log_f.write(s)
            log_f.flush()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except Exception as e:
        print("ERROR_OPEN_SERIAL:", repr(e))
        return 11

    time.sleep(0.5)

    try:
        ser.write(b"\x03")
        ser.flush()
        time.sleep(0.3)
        ser.write(b"\x03")
        ser.flush()
        time.sleep(0.5)
        ser.reset_input_buffer()

        line = (cmd + "\r\n").encode("utf-8")
        ser.write(line)
        ser.flush()

        write_log("\n========== OPENMV_EXEC_START ==========\n")
        write_log(cmd + "\n")

        t0 = time.monotonic()
        buf = ""
        success_time = None

        while True:
            now = time.monotonic()

            if now - t0 > args.timeout:
                write_log("\n========== OPENMV_EXEC_TIMEOUT ==========\n")
                ser.write(b"\x03")
                ser.flush()
                return 12

            chunk = ser.read(512)
            if chunk:
                text = chunk.decode("utf-8", errors="ignore")
                buf += text
                write_log(text)

                for tok in fail_tokens:
                    if tok and tok in buf:
                        write_log("\n========== OPENMV_EXEC_FAIL_TOKEN:{} ==========\n".format(tok))
                        ser.write(b"\x03")
                        ser.flush()
                        return 20

                for tok in success_tokens:
                    if tok and tok in buf and success_time is None:
                        success_time = now
                        write_log("\n========== OPENMV_EXEC_SUCCESS_TOKEN:{} ==========\n".format(tok))

            if success_time is not None and now - success_time >= args.tail_after_success:
                write_log("\n========== OPENMV_EXEC_OK ==========\n")
                return 0

    finally:
        try:
            ser.close()
        except Exception:
            pass
        if log_f:
            log_f.close()


if __name__ == "__main__":
    sys.exit(main())
