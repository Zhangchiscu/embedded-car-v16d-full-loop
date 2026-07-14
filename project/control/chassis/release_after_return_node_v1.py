#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
release_after_return_node_v1.py

Purpose:
    After a full delivery-return loop finishes, automatically run the arm
    place/release action.

Trigger logic:
    WAIT_CONFIRM seen
    → RETURN phase seen
    → IDLE seen again
    → run arm_place_after_return_auto_v1.py once

This avoids releasing during initial IDLE.
"""

import os
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


ARM_PLACE_SCRIPT = "/home/sunrise/project/control/chassis/arm_place_after_return_auto_v1.py"

RETURN_STATES = {
    "WAIT_HOME_VISIBLE",
    "SEARCH_HOME",
    "RETURN_HOME",
}

GRASP_RELATED_STATES = {
    "WAIT_CONFIRM",
}


class ReleaseAfterReturnNode(Node):
    def __init__(self):
        super().__init__("release_after_return_node")

        self.sub_state = self.create_subscription(
            String,
            "/robot_state",
            self.on_robot_state,
            10,
        )

        self.saw_wait_confirm = False
        self.saw_return_phase = False
        self.release_started = False
        self.release_done = False
        self.last_state = None

        self.get_logger().info("ReleaseAfterReturnNode V1 started")
        self.get_logger().info(f"ARM_PLACE_SCRIPT={ARM_PLACE_SCRIPT}")
        self.get_logger().info(
            "Trigger: WAIT_CONFIRM -> RETURN phase -> IDLE -> release arm"
        )

    def on_robot_state(self, msg):
        state = msg.data.strip()
        if state != self.last_state:
            self.get_logger().info(f"robot_state: {self.last_state} -> {state}")
            self.last_state = state

        if state in GRASP_RELATED_STATES:
            self.saw_wait_confirm = True
            self.get_logger().info("saw WAIT_CONFIRM, mark this as a grasp task")

        if state in RETURN_STATES:
            self.saw_return_phase = True
            self.get_logger().info("saw return phase")

        if (
            state == "IDLE"
            and self.saw_wait_confirm
            and self.saw_return_phase
            and not self.release_started
            and not self.release_done
        ):
            self.release_started = True
            self.get_logger().info(
                "Return finished and IDLE reached. Start arm release/place action."
            )
            threading.Thread(target=self.run_release_script, daemon=True).start()

    def run_release_script(self):
        try:
            if not os.path.exists(ARM_PLACE_SCRIPT):
                self.get_logger().error(f"Arm place script not found: {ARM_PLACE_SCRIPT}")
                return

            cmd = ["python3", ARM_PLACE_SCRIPT]
            self.get_logger().info(f"Running: {' '.join(cmd)}")

            proc = subprocess.run(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=40,
            )

            self.get_logger().info("----- arm release script output begin -----")
            for line in proc.stdout.splitlines():
                self.get_logger().info(line)
            self.get_logger().info("----- arm release script output end -----")

            if proc.returncode == 0 and "ARM_PLACE_AFTER_RETURN_AUTO_RESULT OK" in proc.stdout:
                self.release_done = True
                self.get_logger().info("RELEASE_AFTER_RETURN_RESULT OK")
            else:
                self.get_logger().error(
                    f"RELEASE_AFTER_RETURN_RESULT FAIL returncode={proc.returncode}"
                )

        except subprocess.TimeoutExpired:
            self.get_logger().error("RELEASE_AFTER_RETURN_RESULT FAIL timeout")
        except Exception as e:
            self.get_logger().error(f"RELEASE_AFTER_RETURN_RESULT FAIL exception={repr(e)}")


def main():
    rclpy.init()
    node = ReleaseAfterReturnNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt, shutdown")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
