#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
backward_module.py

后退模块：连续 PWM 后退。

当前测试版参数：
    右轮 = 58
    左轮 = 60

测试依据：
1. 右60、左55：稳定偏左；
2. 右55、左60：轻微偏右；
3. 因此下一步取中间值，测试右58、左60。
"""

from chassis_common import (
    reset_board,
    motor1_backward,
    motor2_backward,
    run_for_seconds,
)


# =========================
# 后退补偿参数：测试版
# =========================

BACKWARD_RIGHT_SPEED = 58   # 右轮 motor1
BACKWARD_LEFT_SPEED = 60    # 左轮 motor2


def backward(
    right_speed=BACKWARD_RIGHT_SPEED,
    left_speed=BACKWARD_LEFT_SPEED
):
    """
    双轮后退，带左右轮补偿。

    参数说明：
        right_speed 控制右轮 motor1；
        left_speed 控制左轮 motor2。
    """
    reset_board()
    motor1_backward(right_speed)  # 右轮
    motor2_backward(left_speed)   # 左轮


if __name__ == "__main__":
    print("[TEST] backward_module: 右轮=58，左轮=60，后退2秒")
    run_for_seconds(lambda: backward(), seconds=2.0)
    print("[DONE] backward_module test finished.")