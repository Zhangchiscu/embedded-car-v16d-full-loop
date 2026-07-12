#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
micro_motion_module_SH.py

Motion module for chassis micro movements.

Motor mapping:
    motor1_forward = right wheel forward
    motor2_forward = left wheel forward

Normal navigation motions:
    MICRO_LEFT     = right wheel moves shortly, heading turns slightly left
    MICRO_RIGHT    = left wheel moves shortly, heading turns slightly right
    MICRO_FORWARD  = both wheels move forward shortly, also used as FORWARD_STEP
    MICRO_BACKWARD = both wheels move backward shortly, used by BACK_TO_FINAL_ALIGN

Search-home motions:
    SEARCH_LEFT    = larger left scan motion for SEARCH_HOME
    SEARCH_RIGHT   = larger right scan motion for SEARCH_HOME
"""

import sys
import time

from chassis_common import (
    all_low,
    brake_all,
    motor1_forward,
    motor2_forward,
    motor1_backward,
    motor2_backward,
)


# ============================================================
# Fine micro-turn parameters for normal visual alignment
# ============================================================

MICRO_LEFT_SPEED = 80
MICRO_RIGHT_SPEED = 80
MICRO_LEFT_TIME = 0.040
MICRO_RIGHT_TIME = 0.040


# ============================================================
# Larger scan parameters for SEARCH_HOME
# ============================================================

SEARCH_LEFT_SPEED = 72
SEARCH_RIGHT_SPEED = 72
SEARCH_LEFT_TIME = 0.20
SEARCH_RIGHT_TIME = 0.20
SEARCH_PAUSE_TIME = 0.15


# ============================================================
# Forward-step parameters
# ============================================================

MICRO_FORWARD_RIGHT_SPEED = 75
MICRO_FORWARD_LEFT_SPEED =80
MICRO_FORWARD_TIME = 0.60


# ============================================================
# Backward recovery parameters
# Used when Z is already in ARRIVED range but lateral X is not aligned.
# motor1 = right wheel, motor2 = left wheel
# ============================================================

MICRO_BACKWARD_RIGHT_SPEED = 72
MICRO_BACKWARD_LEFT_SPEED = 68
MICRO_BACKWARD_TIME = 0.28


# ============================================================
# Stop / brake parameters
# ============================================================

USE_BRAKE_AFTER_TURN = False
USE_BRAKE_AFTER_FORWARD_STEP = False
FORWARD_STEP_BRAKE_TIME = 0.01
MICRO_PAUSE_TIME = 0.10


def stop_all():
    all_low()


def stop_after_turn():
    if USE_BRAKE_AFTER_TURN:
        brake_all(duration=0.005, then_coast=True)
    else:
        stop_all()


def stop_after_forward_step():
    if USE_BRAKE_AFTER_FORWARD_STEP:
        brake_all(duration=FORWARD_STEP_BRAKE_TIME, then_coast=True)
    else:
        stop_all()


def micro_left(speed=MICRO_LEFT_SPEED, duration=MICRO_LEFT_TIME):
    print(f"[MICRO] micro_left: right wheel forward, speed={speed}, duration={duration}")

    stop_all()
    time.sleep(0.02)

    motor1_forward(speed)
    time.sleep(duration)

    stop_after_turn()
    time.sleep(MICRO_PAUSE_TIME)

    return True


def micro_right(speed=MICRO_RIGHT_SPEED, duration=MICRO_RIGHT_TIME):
    print(f"[MICRO] micro_right: left wheel forward, speed={speed}, duration={duration}")

    stop_all()
    time.sleep(0.02)

    motor2_forward(speed)
    time.sleep(duration)

    stop_after_turn()
    time.sleep(MICRO_PAUSE_TIME)

    return True


def search_left(speed=SEARCH_LEFT_SPEED, duration=SEARCH_LEFT_TIME):
    print(f"[SEARCH] search_left: right wheel forward, speed={speed}, duration={duration}")

    stop_all()
    time.sleep(0.02)

    motor1_forward(speed)
    time.sleep(duration)

    stop_after_turn()
    time.sleep(SEARCH_PAUSE_TIME)

    return True


def search_right(speed=SEARCH_RIGHT_SPEED, duration=SEARCH_RIGHT_TIME):
    print(f"[SEARCH] search_right: left wheel forward, speed={speed}, duration={duration}")

    stop_all()
    time.sleep(0.02)

    motor2_forward(speed)
    time.sleep(duration)

    stop_after_turn()
    time.sleep(SEARCH_PAUSE_TIME)

    return True


def micro_forward(
    right_speed=MICRO_FORWARD_RIGHT_SPEED,
    left_speed=MICRO_FORWARD_LEFT_SPEED,
    duration=MICRO_FORWARD_TIME,
):
    print(
        f"[MICRO] micro_forward / forward_step: "
        f"right={right_speed}, left={left_speed}, duration={duration}"
    )

    stop_all()
    time.sleep(0.02)

    motor1_forward(right_speed)
    motor2_forward(left_speed)
    time.sleep(duration)

    stop_after_forward_step()
    time.sleep(MICRO_PAUSE_TIME)

    return True


def micro_backward(
    right_speed=MICRO_BACKWARD_RIGHT_SPEED,
    left_speed=MICRO_BACKWARD_LEFT_SPEED,
    duration=MICRO_BACKWARD_TIME,
):
    """
    Short backward recovery step:
        right wheel = 58
        left wheel  = 60

    This is not the normal BACKWARD command. It is a pulse motion used by
    target_3d state machine when the robot is already close to the tag
    but lateral alignment is not acceptable.
    """
    print(
        f"[MICRO] micro_backward / backward_step: "
        f"right={right_speed}, left={left_speed}, duration={duration}"
    )

    stop_all()
    time.sleep(0.02)

    motor1_backward(right_speed)
    motor2_backward(left_speed)
    time.sleep(duration)

    stop_all()
    time.sleep(MICRO_PAUSE_TIME)

    return True


def run_named_action(name: str):
    name = name.strip().lower()

    actions = {
        "micro_left": micro_left,
        "left": micro_left,
        "micro_right": micro_right,
        "right": micro_right,
        "search_left": search_left,
        "search_right": search_right,
        "micro_forward": micro_forward,
        "forward_step": micro_forward,
        "micro_backward": micro_backward,
        "backward_step": micro_backward,
    }

    if name not in actions:
        print("[ERROR] unknown action:", name)
        print("valid actions:", ", ".join(sorted(actions.keys())))
        return False

    actions[name]()
    return True


if __name__ == "__main__":
    if len(sys.argv) >= 2:
        ok = run_named_action(sys.argv[1])
        sys.exit(0 if ok else 1)

    print("[INFO] usage:")
    print("  python3 micro_motion_module_SH.py micro_left")
    print("  python3 micro_motion_module_SH.py micro_right")
    print("  python3 micro_motion_module_SH.py search_left")
    print("  python3 micro_motion_module_SH.py search_right")
    print("  python3 micro_motion_module_SH.py forward_step")
    print("  python3 micro_motion_module_SH.py micro_backward")
    print("  python3 micro_motion_module_SH.py backward_step")
