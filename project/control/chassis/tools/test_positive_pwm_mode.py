#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import Hobot.GPIO as GPIO

AIN1 = 29
AIN2 = 31
BIN1 = 28
BIN2 = 27
PWM_FREQ = 1000

pins = [AIN1, AIN2, BIN1, BIN2]


def release_all():
    """释放全部 GPIO，避免 channel in use。"""
    try:
        GPIO.cleanup()
    except Exception:
        pass
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BOARD)


def hold_all_low():
    """四个输入脚持续拉低，让车停住。"""
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BOARD)
    for p in pins:
        GPIO.setup(p, GPIO.OUT)
        GPIO.output(p, GPIO.LOW)


def run_pwm_test(pwm_pin, low_pin, other_low_pins, speed, duration=3.0):
    """
    正相 PWM 测试：
    一个脚固定 LOW，另一个脚输出 PWM。
    注意：pwm_pin 不能提前 GPIO.setup。
    """
    release_all()

    # 只设置非 PWM 脚
    GPIO.setup(low_pin, GPIO.OUT)
    GPIO.output(low_pin, GPIO.LOW)

    for p in other_low_pins:
        GPIO.setup(p, GPIO.OUT)
        GPIO.output(p, GPIO.LOW)

    speed = max(0, min(100, int(speed)))

    pwm = None

    try:
        if speed <= 0:
            GPIO.setup(pwm_pin, GPIO.OUT)
            GPIO.output(pwm_pin, GPIO.LOW)
            time.sleep(duration)

        elif speed >= 100:
            GPIO.setup(pwm_pin, GPIO.OUT)
            GPIO.output(pwm_pin, GPIO.HIGH)
            time.sleep(duration)

        else:
            pwm = GPIO.PWM(pwm_pin, PWM_FREQ)
            pwm.ChangeDutyCycle(speed)
            pwm.start(speed)
            time.sleep(duration)

    finally:
        if pwm is not None:
            try:
                pwm.ChangeDutyCycle(0)
                pwm.stop()
            except Exception:
                pass

        release_all()
        hold_all_low()


def test_right_wheel():
    print("\n[TEST] 右轮正相 PWM：AIN1=LOW, AIN2=PWM")

    for speed in [20, 50, 80, 100]:
        print("\n==============================")
        print(f"[RIGHT] speed={speed}，运行3秒")
        run_pwm_test(
            pwm_pin=AIN2,
            low_pin=AIN1,
            other_low_pins=[BIN1, BIN2],
            speed=speed,
            duration=3.0
        )
        time.sleep(2)


def test_left_wheel():
    print("\n[TEST] 左轮正相 PWM：BIN2=LOW, BIN1=PWM")

    for speed in [20, 50, 80, 100]:
        print("\n==============================")
        print(f"[LEFT] speed={speed}，运行3秒")
        run_pwm_test(
            pwm_pin=BIN1,
            low_pin=BIN2,
            other_low_pins=[AIN1, AIN2],
            speed=speed,
            duration=3.0
        )
        time.sleep(2)


def main():
    try:
        hold_all_low()
        print("[INFO] 小车已停车。请架空测试。")
        time.sleep(2)

        test_right_wheel()
        test_left_wheel()

    except KeyboardInterrupt:
        print("\n[INFO] 手动中断")

    finally:
        release_all()
        hold_all_low()
        print("[DONE] 四个输入脚保持 LOW")


if __name__ == "__main__":
    main()