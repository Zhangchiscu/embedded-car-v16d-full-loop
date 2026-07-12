#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
interaction_feedback_node.py

作用：
把按钮确认和蜂鸣器反馈接入主状态机。
在终端层面会告知此时状态机所处的状态，并通过鸣叫次数来告知（无电脑运行终端的情况下）
功能：
1. 订阅 /robot_state
2. WAIT_CONFIRM 时提示按键确认
3. 按键按下后发布 /confirm_btn=True
4. DELIVERY_DONE 时蜂鸣完成提示
5. SAFE_STOP 时蜂鸣异常提示

硬件接线：
按钮：
    OUT -> X5 物理 11 号脚
    VCC -> X5 物理 1 号脚 3.3V
    GND -> X5 物理 6 号脚 GND

蜂鸣器：
    SIG -> X5 物理 13 号脚
    VCC -> X5 物理 1 号脚 3.3V
    GND -> X5 物理 6 号脚 GND
"""
#在状态机正常工作的情况下，如果主状态机真实进入 WAIT_CONFIRM，它会发布 /robot_state=WAIT_CONFIRM。交互节点收到这个状态后，蜂鸣器会先响一次，用来提示“请按确认按钮”，即使不按按钮也会响。
#随后如果按下按钮，交互节点会读取到按钮触发信号，并根据最近收到的 /robot_state 判断当前是否处于 WAIT_CONFIRM。如果是，交互节点就发布 /confirm_btn=True。
#主状态机收到 /confirm_btn=True 后，才会从 WAIT_CONFIRM 进入 DELIVERY_DONE。随后状态机发布 /robot_state=DELIVERY_DONE，交互节点收到后控制蜂鸣器响两次，表示任务完成。
#叫三声则说明系统异常停止，请检查目标丢失/超时/流程错误
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool

import Hobot.GPIO as GPIO


BUTTON_PIN = 11
BUZZER_PIN = 13


class InteractionFeedbackNode(Node):
    def __init__(self):
        super().__init__('interaction_feedback_node')

        # 当前状态
        self.current_state = 'IDLE'
        self.last_state = None

        # 按键去抖
        self.last_button_state = GPIO.LOW
        self.last_press_time = 0.0
        self.debounce_time = 0.05

        # ROS2 发布 / 订阅
        self.confirm_pub = self.create_publisher(Bool, '/confirm_btn', 10)

        self.state_sub = self.create_subscription(
            String,
            '/robot_state',
            self.robot_state_callback,
            10
        )

        # GPIO 初始化
        self.init_gpio()

        # 20ms 轮询一次按钮
        self.button_timer = self.create_timer(0.02, self.button_loop)

        self.get_logger().info('InteractionFeedbackNode started.')
        self.get_logger().info('Waiting for /robot_state ...')

    # =========================
    # GPIO 初始化与清理
    # =========================

    def init_gpio(self):
        GPIO.setwarnings(False)

        try:
            GPIO.cleanup(BUTTON_PIN)
        except Exception:
            pass

        try:
            GPIO.cleanup(BUZZER_PIN)
        except Exception:
            pass

        GPIO.setmode(GPIO.BOARD)

        GPIO.setup(BUTTON_PIN, GPIO.IN)
        GPIO.setup(BUZZER_PIN, GPIO.OUT)
        GPIO.output(BUZZER_PIN, GPIO.LOW)

    def cleanup_gpio(self):
        try:
            GPIO.output(BUZZER_PIN, GPIO.LOW)
        except Exception:
            pass

        try:
            GPIO.cleanup(BUTTON_PIN)
        except Exception:
            pass

        try:
            GPIO.cleanup(BUZZER_PIN)
        except Exception:
            pass

    # =========================
    # 蜂鸣器控制
    # =========================

    def beep(self, duration=0.2):
        """
        单次蜂鸣。
        """
        GPIO.output(BUZZER_PIN, GPIO.HIGH)
        time.sleep(duration)
        GPIO.output(BUZZER_PIN, GPIO.LOW)

    def beep_done(self):
        """
        完成提示：短响两声。
        """
        self.get_logger().info('[FEEDBACK] DELIVERY_DONE: 蜂鸣完成提示')
        self.beep(0.15)
        time.sleep(0.10)
        self.beep(0.15)

    def beep_error(self):
        """
        异常提示：较长响三声。
        """
        self.get_logger().warn('[FEEDBACK] SAFE_STOP: 蜂鸣异常提示')
        for _ in range(3):
            self.beep(0.30)
            time.sleep(0.15)

    # =========================
    # 状态订阅回调
    # =========================

    def robot_state_callback(self, msg: String):
        state = msg.data.strip()
        self.current_state = state

        # 只在状态发生变化时触发提示，避免 10Hz 重复蜂鸣
        if state == self.last_state:
            return

        self.last_state = state

        self.get_logger().info(f'[STATE] robot_state = {state}')

        if state == 'WAIT_CONFIRM':
            self.show_wait_confirm()

        elif state == 'DELIVERY_DONE':
            self.show_delivery_done()

        elif state == 'SAFE_STOP':
            self.show_safe_stop()

    # =========================
    # 不同状态的反馈
    # =========================

    def show_wait_confirm(self):
        """
        WAIT_CONFIRM 状态：提示按键确认。
        目前用终端日志代替 OLED。
        后续如果有 OLED，把这里换成 OLED 显示函数即可。
        """
        self.get_logger().info('[PROMPT] WAIT_CONFIRM: 请按下确认按钮。')
        # 可选：轻响一声提醒
        self.beep(0.08)

    def show_delivery_done(self):
        """
        DELIVERY_DONE 状态：完成提示。
        """
        self.get_logger().info('[PROMPT] DELIVERY_DONE: 任务完成。')
        self.beep_done()

    def show_safe_stop(self):
        """
        SAFE_STOP 状态：异常提示。
        """
        self.get_logger().warn('[PROMPT] SAFE_STOP: 系统异常停止，请检查目标丢失/超时/流程错误。')
        self.beep_error()

    # =========================
    # 按钮检测
    # =========================

    def button_loop(self):
        current = GPIO.input(BUTTON_PIN)
        now = time.time()

        # 检测上升沿：LOW -> HIGH
        if current == GPIO.HIGH and self.last_button_state == GPIO.LOW:
            if now - self.last_press_time > self.debounce_time:
                time.sleep(0.03)

                if GPIO.input(BUTTON_PIN) == GPIO.HIGH:
                    self.last_press_time = now
                    self.on_button_pressed()

        self.last_button_state = current

    def on_button_pressed(self):
        """
        按钮按下后的逻辑。
        只有 WAIT_CONFIRM 状态下才发布确认。
        """
        self.get_logger().info(f'[BUTTON] 按钮按下，当前状态={self.current_state}')

        if self.current_state == 'WAIT_CONFIRM':
            msg = Bool()
            msg.data = True
            self.confirm_pub.publish(msg)

            self.get_logger().info('[BUTTON] 已发布 /confirm_btn=True')
            self.beep(0.08)

        else:
            self.get_logger().warn(
                f'[BUTTON] 当前不是 WAIT_CONFIRM，忽略确认。current_state={self.current_state}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = InteractionFeedbackNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt: shutting down interaction node.')

    finally:
        node.cleanup_gpio()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()