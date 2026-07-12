#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
chassis_common.py

底盘电机底层控制文件。

当前版本：AT8236 正相 PWM / 快衰减模式

实际接线：
    AIN1 = BOARD 29
    AIN2 = BOARD 31
    BIN1 = BOARD 28
    BIN2 = BOARD 27

轮子映射：
    motor1 = 右轮
    motor2 = 左轮

核心控制原则：
1. 不再使用旧版“反相 PWM”：duty = 100 - speed
2. 改为正相 PWM：duty = speed
3. speed 越大，轮子越快
4. duty=0 和 duty=100 不交给 PWM，而是直接 GPIO LOW / HIGH
5. cleanup() 不释放 GPIO，只保持四个输入脚 LOW，避免 AT8236 输入悬空
"""

import time
import Hobot.GPIO as GPIO


# =========================
# 引脚定义：BOARD 编号
# =========================

AIN1 = 29
AIN2 = 31
BIN1 = 28
BIN2 = 27

MOTOR_PINS = [AIN1, AIN2, BIN1, BIN2]

PWM_FREQ = 1000

# 你们测试发现 speed=20 不启动，50 开始比较有效
DEFAULT_SPEED = 60
MIN_EFFECTIVE_SPEED = 50

active_pwms = {}


# =========================
# 基础工具函数
# =========================

def init_board():
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BOARD)


def clamp_speed(speed):
    try:
        speed = int(speed)
    except Exception:
        speed = DEFAULT_SPEED

    if speed < 0:
        speed = 0
    if speed > 100:
        speed = 100

    return speed


def speed_to_duty(speed):
    """
    正相 PWM：
        speed 越大，duty 越大。

    注意：
        speed=20 可能低于电机启动阈值；
        正式运行建议 speed >= 50。
    """
    return clamp_speed(speed)


def stop_pwm_on_pin(pin):
    """
    停止某个 pin 上的 PWM。

    注意：
    - 如果后续要在该 pin 上重新创建 PWM，需要先释放这个 pin。
    - 但程序最终停车时不能 GPIO.cleanup() 后结束，否则输入脚可能悬空。
    """
    global active_pwms

    if pin in active_pwms:
        try:
            active_pwms[pin].ChangeDutyCycle(0)
        except Exception:
            pass

        try:
            active_pwms[pin].stop()
        except Exception:
            pass

        try:
            del active_pwms[pin]
        except Exception:
            pass

    try:
        GPIO.cleanup(pin)
    except Exception:
        pass

    init_board()


def stop_all_pwms():
    global active_pwms

    for pin in list(active_pwms.keys()):
        stop_pwm_on_pin(pin)

    active_pwms = {}


def set_high(pin):
    """
    将某个输入脚设置为 HIGH。
    """
    init_board()
    stop_pwm_on_pin(pin)

    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.HIGH)


def set_low(pin):
    """
    将某个输入脚设置为 LOW。
    """
    init_board()
    stop_pwm_on_pin(pin)

    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)


def pwm_output(pin, duty):
    """
    在指定 pin 上输出正相 PWM。

    关键：
    1. PWM pin 不能提前 GPIO.setup(pin, GPIO.OUT)
    2. duty=0：不用 PWM，直接 LOW
    3. duty=100：不用 PWM，直接 HIGH
    4. 1~99：才创建 PWM 对象
    """
    global active_pwms

    duty = max(0, min(100, int(duty)))

    init_board()
    stop_pwm_on_pin(pin)

    if duty <= 0:
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.LOW)
        return

    if duty >= 100:
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.HIGH)
        return

    pwm = GPIO.PWM(pin, PWM_FREQ)

    try:
        pwm.ChangeDutyCycle(duty)
    except Exception:
        pass

    pwm.start(duty)
    active_pwms[pin] = pwm


# =========================
# 停车 / 滑行 / 刹车
# =========================

def coast_all():
    """
    滑行 / 休眠停车：
        AIN1=0, AIN2=0, BIN1=0, BIN2=0

    按 AT8236 表：
        IN1=0, IN2=0 -> 滑行/休眠
    """
    stop_all_pwms()

    init_board()
    for pin in MOTOR_PINS:
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.LOW)


def all_low():
    """
    兼容旧代码命名。
    """
    coast_all()


def brake_all(duration=0.02, then_coast=True):
    """
    短刹车：
        AIN1=1, AIN2=1, BIN1=1, BIN2=1

    按 AT8236 表：
        IN1=1, IN2=1 -> 刹车

    注意：
        不建议长时间刹车，先用 10~20ms。
    """
    stop_all_pwms()

    init_board()
    for pin in MOTOR_PINS:
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.HIGH)

    time.sleep(duration)

    if then_coast:
        coast_all()


def cleanup():
    """
    安全停车。

    重要：
    不调用 GPIO.cleanup()。
    原因：
        GPIO.cleanup() 会释放引脚，使 AT8236 输入端悬空，
        你们已经实测会导致小车重新乱动。
    """
    try:
        coast_all()
    except Exception:
        pass


def reset_board():
    """
    动作开始前重置输出状态。
    不做 GPIO.cleanup() 后退出，只把电机输入保持 LOW。
    """
    coast_all()


# =========================
# 单轮动作：正相 PWM 快衰减模式
# =========================

def motor1_forward(speed=DEFAULT_SPEED):
    """
    motor1 = 右轮前进。

    正相 PWM 快衰减：
        AIN1 = LOW
        AIN2 = PWM

    你们实测该模式下：
        speed=20 不动；
        speed=50~100 逐渐变快。
    """
    duty = speed_to_duty(speed)

    # PWM 脚不能提前 setup，所以只设置非 PWM 脚 AIN1
    set_low(AIN1)
    pwm_output(AIN2, duty)


def motor1_backward(speed=DEFAULT_SPEED):
    """
    motor1 = 右轮后退。

    正相 PWM 快衰减：
        AIN2 = LOW
        AIN1 = PWM
    """
    duty = speed_to_duty(speed)

    set_low(AIN2)
    pwm_output(AIN1, duty)


def motor2_forward(speed=DEFAULT_SPEED):
    """
    motor2 = 左轮前进。

    正相 PWM 快衰减：
        BIN2 = LOW
        BIN1 = PWM
    """
    duty = speed_to_duty(speed)

    set_low(BIN2)
    pwm_output(BIN1, duty)


def motor2_backward(speed=DEFAULT_SPEED):
    """
    motor2 = 左轮后退。

    正相 PWM 快衰减：
        BIN1 = LOW
        BIN2 = PWM
    """
    duty = speed_to_duty(speed)

    set_low(BIN1)
    pwm_output(BIN2, duty)


# =========================
# 测试工具
# =========================

def run_for_seconds(action_func, seconds=2.0, brake=False):
    """
    执行动作若干秒后停车。
    """
    try:
        reset_board()
        action_func()
        time.sleep(seconds)

        if brake:
            brake_all(duration=0.02, then_coast=True)
        else:
            cleanup()

    except KeyboardInterrupt:
        cleanup()
        raise