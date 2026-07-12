#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
forward_module.py

前进模块：带左右轮速度补偿。

当前实测结论：
1. motor1_forward = 右轮前进；
2. motor2_forward = 左轮前进；
3. 60 / 60 时小车稳定轻微向左偏；
4. 55 / 60 时基本抵消系统性左偏；
5. 因此前进默认采用：右轮=55，左轮=60。
"""

from chassis_common import (
    reset_board,
    motor1_forward,
    motor2_forward,
    run_for_seconds,
)


# =========================
# 前进补偿参数
# =========================

FORWARD_RIGHT_SPEED = 75   # 右轮 motor1
FORWARD_LEFT_SPEED = 75    # 左轮 motor2


def forward(
    right_speed=FORWARD_RIGHT_SPEED,
    left_speed=FORWARD_LEFT_SPEED
):
    """
    双轮前进，带左右轮速度补偿。

    参数说明：
        right_speed 控制右轮 motor1；
        left_speed 控制左轮 motor2。

    默认值：
        右轮=75，左轮=75。
    """
    reset_board()
    motor1_forward(right_speed)   # 右轮
    motor2_forward(left_speed)    # 左轮


if __name__ == "__main__":
    print("[TEST] forward_module: 右轮=55，左轮=60，运行3秒")
    run_for_seconds(lambda: forward(), seconds=3.0)
    print("[DONE] forward_module test finished.")
