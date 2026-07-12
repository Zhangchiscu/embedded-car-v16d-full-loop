#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
obvious_turn_demo.py

功能：
1. 小车先直行一小段；
2. 明显左转或右转；
3. 转弯后继续向新方向前进；
4. 最后停止。

注意：
- 这不是精准 90° 闭环控制；
- 转弯角度由 TURN_TIME 和 TURN_SPEED 决定；
- 第一次测试必须车轮悬空，确认方向无误后再落地低速测试。
"""

import sys
import time

from chassis_common import (
    reset_board,
    set_low,
    motor1_forward,
    motor2_forward,
    DEFAULT_SPEED,
    AIN1,
    AIN2,
    BIN1,
    BIN2,
)


# =========================
# 可调参数区
# =========================

# 如果 DEFAULT_SPEED 太快，就手动改成较小值，例如 25、30、35
FORWARD_SPEED = DEFAULT_SPEED
TURN_SPEED = DEFAULT_SPEED

# 前进时间
FORWARD_BEFORE_TURN_TIME = 1.0

# 转弯时间：越大，转得越明显
# 如果转弯不明显，先改成 2.5 或 3.0
TURN_TIME = 2.0

# 转弯后继续前进时间
FORWARD_AFTER_TURN_TIME = 1.2

# 每个动作之间停顿，防止瞬态冲击
PAUSE_TIME = 0.5


# =========================
# 基础动作函数
# =========================

def stop_all():
    """
    停止两个电机：
    AIN1/AIN2 控制电机1；
    BIN1/BIN2 控制电机2。
    """
    set_low(AIN1)
    set_low(AIN2)
    set_low(BIN1)
    set_low(BIN2)


def forward(speed=FORWARD_SPEED):
    """
    两个轮子同时前进。
    """
    reset_board()
    motor1_forward(speed)
    motor2_forward(speed)


def curve_left(speed=TURN_SPEED):
    """
    明显左转：
    左轮停止，右轮前进。

    前提假设：
    motor1 = 右轮
    motor2 = 左轮
    """
    reset_board()

    # 左轮停
    set_low(AIN1)
    set_low(AIN2)

    # 右轮前进
    motor1_forward(speed)


def curve_right(speed=TURN_SPEED):
    """
    明显右转：
    右轮停止，左轮前进。

    前提假设：
    motor1 = 左轮
    motor2 = 右轮
    """
    reset_board()

    # 右轮停
    set_low(BIN1)
    set_low(BIN2)

    # 左轮前进
    motor2_forward(speed)


def run_action(action_func, duration):
    """
    执行动作 duration 秒。
    """
    action_func()
    time.sleep(duration)


# =========================
# 路径演示函数
# =========================

def run_left_route():
    """
    直行 → 左转 → 再直行
    """
    print("[INFO] Route: forward -> left turn -> forward")

    run_action(lambda: forward(FORWARD_SPEED), FORWARD_BEFORE_TURN_TIME)

    stop_all()
    time.sleep(PAUSE_TIME)

    run_action(lambda: curve_left(TURN_SPEED), TURN_TIME)

    stop_all()
    time.sleep(PAUSE_TIME)

    run_action(lambda: forward(FORWARD_SPEED), FORWARD_AFTER_TURN_TIME)

    stop_all()


def run_right_route():
    """
    直行 → 右转 → 再直行
    """
    print("[INFO] Route: forward -> right turn -> forward")

    run_action(lambda: forward(FORWARD_SPEED), FORWARD_BEFORE_TURN_TIME)

    stop_all()
    time.sleep(PAUSE_TIME)

    run_action(lambda: curve_right(TURN_SPEED), TURN_TIME)

    stop_all()
    time.sleep(PAUSE_TIME)

    run_action(lambda: forward(FORWARD_SPEED), FORWARD_AFTER_TURN_TIME)

    stop_all()


# =========================
# 主程序入口
# =========================

if __name__ == "__main__":
    direction = "left"

    if len(sys.argv) >= 2:
        direction = sys.argv[1].lower()

    try:
        reset_board()
        stop_all()
        time.sleep(1.0)

        if direction == "left":
            run_left_route()
        elif direction == "right":
            run_right_route()
        else:
            print("[ERROR] Usage:")
            print("  python3 obvious_turn_demo.py left")
            print("  python3 obvious_turn_demo.py right")

    except KeyboardInterrupt:
        print("\n[INFO] KeyboardInterrupt: stop motors.")

    finally:
        stop_all()
        time.sleep(0.2)
        reset_board()
        print("[INFO] Motors stopped.")