#!/usr/bin/env bash
set +e

source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash 2>/dev/null || true
source ~/tros_ws/install/setup.bash 2>/dev/null || true

python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String

TASK_ID = 2
WAIT_SUB_TIMEOUT = 8.0
ACK_TIMEOUT = 10.0
PUB_PERIOD = 0.20

ACK_STATES = {
    "NAV_TO_TAG",
    "WAIT_TARGET_VISIBLE",
    "APPROACH",
    "RETURN_HOME",
    "SEARCH_HOME",
    "FINAL_ALIGN",
}

class TaskSenderAck(Node):
    def __init__(self):
        super().__init__('task2_ack_sender')
        self.pub = self.create_publisher(Int32, '/task_target', 10)
        self.robot_state = None
        self.create_subscription(String, '/robot_state', self.on_state, 10)

    def on_state(self, msg):
        self.robot_state = msg.data.strip()

    def task_subscriber_nodes(self):
        infos = self.get_subscriptions_info_by_topic('/task_target')
        names = sorted(set(i.node_name for i in infos))
        return names

def main():
    rclpy.init()
    node = TaskSenderAck()

    print("========== TASK2 ACK SENDER ==========")
    print("[INFO] Waiting for /task_target subscribers: main_state_node + target_3d_monitor")

    deadline = time.time() + WAIT_SUB_TIMEOUT
    names = []

    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        names = node.task_subscriber_nodes()
        print(f"[INFO] /task_target subscribers: {names}")

        if "main_state_node" in names and "target_3d_monitor" in names:
            break

        time.sleep(0.2)

    if "main_state_node" not in names:
        print("[FAIL] main_state_node is not subscribed to /task_target")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    if "target_3d_monitor" not in names:
        print("[FAIL] target_3d_monitor is not subscribed to /task_target")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    print("[OK] required /task_target subscribers are ready")

    # 先采样当前状态，避免误判。
    print("[INFO] Sampling current /robot_state before sending...")
    sample_deadline = time.time() + 1.0
    while time.time() < sample_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.robot_state is not None:
            break

    print(f"[INFO] current robot_state={node.robot_state}")

    msg = Int32()
    msg.data = TASK_ID

    print("[INFO] Publishing /task_target=2 until ACK...")
    ack_deadline = time.time() + ACK_TIMEOUT
    count = 0
    acked = False

    while time.time() < ack_deadline:
        node.pub.publish(msg)
        count += 1
        print(f"[PUB] /task_target=2 #{count}")

        end = time.time() + PUB_PERIOD
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            state = node.robot_state
            if state in ACK_STATES:
                print(f"[ACK] robot_state={state}")
                acked = True
                break

        if acked:
            break

    if not acked:
        print(f"[FAIL] task_target=2 was published {count} times, but robot_state did not enter ACK states")
        print(f"[FAIL] last robot_state={node.robot_state}")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2)

    print("[OK] task_target=2 accepted by state machine")
    node.destroy_node()
    rclpy.shutdown()

main()
PY
