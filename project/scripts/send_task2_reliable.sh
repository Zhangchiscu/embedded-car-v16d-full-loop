#!/usr/bin/env bash
set +e

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

class TaskSender(Node):
    def __init__(self):
        super().__init__('task2_reliable_sender')
        self.pub = self.create_publisher(Int32, '/task_target', 10)

def main():
    rclpy.init()
    node = TaskSender()

    print("========== reliable task sender ==========")
    print("Waiting for /task_target subscribers...")

    deadline = time.time() + 5.0
    sub_count = 0

    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        sub_count = node.pub.get_subscription_count()
        print(f"subscription_count={sub_count}")
        if sub_count >= 1:
            break
        time.sleep(0.2)

    if sub_count < 1:
        print("[FAIL] no /task_target subscriber found")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    msg = Int32()
    msg.data = 2

    print("Publishing /task_target=2 repeatedly...")
    for i in range(20):
        node.pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        print(f"publish {i+1}/20: data=2")
        time.sleep(0.15)

    print("[OK] task_target=2 published reliably")
    node.destroy_node()
    rclpy.shutdown()

main()
PY
