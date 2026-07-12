import time
from enum import Enum

import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from std_msgs.msg import String, Int32, Bool

IMAGE_W = 640
CENTER_X = IMAGE_W / 2.0


class State(Enum):
    IDLE = 0
    NAV_TO_TAG = 1
    ALIGN = 2
    WAIT_CONFIRM = 3
    DELIVERY_DONE = 4
    RETURN_HOME = 5
    SAFE_STOP = 6


class MainStateNode(Node):
    def __init__(self):
        super().__init__('main_state_node')

        # ===== 状态变量 =====
        self.state = State.IDLE
        self.target_id = None
        self.current_tag = None
        self.last_seen_time = None
        self.wait_start_time = None

        # 新增：用于放宽“还没第一次看到标签”时的 SAFE_STOP 条件
        self.nav_start_time = None
        self.return_start_time = None

        # ===== 参数 =====
        self.nav_deadband = 30
        self.align_deadband = 10

        # 丢牌超时：统一放宽到 >5 s
        self.lost_timeout = 6.0

        # 首次搜索目标的允许时间（任务刚下发，但还没第一次看到目标）
        self.initial_search_timeout = 8.0

        # 返回 home 时，第一次找 home 牌允许更久一点
        self.return_search_timeout = 8.0

        # WAIT_CONFIRM 等待确认时间也放宽
        self.wait_timeout = 20.0

        self.align_span_thresh = 180
        self.done_span_thresh = 220

        # ===== 发布器 =====
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.cmd_pub = self.create_publisher(String, '/nav_cmd', 10)

        # ===== 订阅器 =====
        self.det_sub = self.create_subscription(
            AprilTagDetectionArray,
            '/detections',
            self.det_callback,
            10
        )
        self.task_sub = self.create_subscription(
            Int32,
            '/task_target',
            self.task_callback,
            10
        )
        self.confirm_sub = self.create_subscription(
            Bool,
            '/confirm_btn',
            self.confirm_callback,
            10
        )

        # ===== 主循环 =====
        self.timer = self.create_timer(0.1, self.loop)

        self.get_logger().info('MainStateNode started. STATE=IDLE')
        self.get_logger().info(
            f'params: lost_timeout={self.lost_timeout}s, '
            f'initial_search_timeout={self.initial_search_timeout}s, '
            f'return_search_timeout={self.return_search_timeout}s, '
            f'wait_timeout={self.wait_timeout}s'
        )

    # =========================
    # 回调区
    # =========================
    def task_callback(self, msg: Int32):
        self.target_id = msg.data
        self.current_tag = None
        self.last_seen_time = None
        self.nav_start_time = time.time()
        self.state = State.NAV_TO_TAG
        self.get_logger().info(f'Task received. target_id={self.target_id}, STATE=NAV_TO_TAG')

    def confirm_callback(self, msg: Bool):
        if msg.data and self.state == State.WAIT_CONFIRM:
            self.state = State.DELIVERY_DONE
            self.get_logger().info('Confirm received. STATE=DELIVERY_DONE')

    def det_callback(self, msg: AprilTagDetectionArray):
        self.current_tag = None

        if self.target_id is None:
            return

        for d in msg.detections:
            if d.id == self.target_id:
                cx = float(d.centre.x)
                cy = float(d.centre.y)
                ex = cx - CENTER_X
                xs = [p.x for p in d.corners]
                span_x = max(xs) - min(xs)

                self.current_tag = {
                    'id': int(d.id),
                    'cx': cx,
                    'cy': cy,
                    'ex': ex,
                    'span_x': span_x,
                    'margin': float(d.decision_margin)
                }
                self.last_seen_time = time.time()
                break

    # =========================
    # 工具函数
    # =========================
    def publish_state(self):
        msg = String()
        msg.data = self.state.name
        self.state_pub.publish(msg)

    def publish_cmd(self, text: str):
        msg = String()
        msg.data = text
        self.cmd_pub.publish(msg)

    def tag_lost(self):
        """
        只有在“之前至少看见过一次目标”的前提下，
        才用 last_seen_time 判断是不是丢牌太久。
        """
        if self.last_seen_time is None:
            return False
        return (time.time() - self.last_seen_time) > self.lost_timeout

    def initial_search_too_long(self):
        """
        任务刚开始、还没第一次看到目标牌时，
        允许一段更长的搜索时间，避免立刻 SAFE_STOP。
        """
        if self.nav_start_time is None:
            return False
        if self.last_seen_time is not None:
            return False
        return (time.time() - self.nav_start_time) > self.initial_search_timeout

    def return_search_too_long(self):
        """
        返航刚开始、还没第一次看到 home 牌时，
        允许更长的搜索时间。
        """
        if self.return_start_time is None:
            return False
        if self.last_seen_time is not None:
            return False
        return (time.time() - self.return_start_time) > self.return_search_timeout

    # =========================
    # 主循环
    # =========================
    def loop(self):
        self.publish_state()

        # 1. IDLE
        if self.state == State.IDLE:
            self.publish_cmd('STOP')
            return

        # 2. NAV_TO_TAG
        if self.state == State.NAV_TO_TAG:
            if self.current_tag is None:
                self.publish_cmd('STOP')

                # 两种情况才进入 SAFE_STOP：
                # 1）已经看见过目标，但后来连续丢了超过 lost_timeout
                # 2）从任务开始到现在，一次都没看见，且超过 initial_search_timeout
                if self.tag_lost() or self.initial_search_too_long():
                    self.state = State.SAFE_STOP
                    self.get_logger().info('Tag search timeout in NAV_TO_TAG. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            if span_x > self.align_span_thresh:
                self.state = State.ALIGN
                self.get_logger().info('STATE=ALIGN')
                return

            if ex < -self.nav_deadband:
                self.publish_cmd('LEFT')
            elif ex > self.nav_deadband:
                self.publish_cmd('RIGHT')
            else:
                self.publish_cmd('FORWARD')
            return

        # 3. ALIGN
        if self.state == State.ALIGN:
            if self.current_tag is None:
                self.publish_cmd('STOP')

                # ALIGN 阶段也放宽，只在真正持续丢牌超过 6s 后再 SAFE_STOP
                if self.tag_lost():
                    self.state = State.SAFE_STOP
                    self.get_logger().info('Tag lost in ALIGN for too long. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            if abs(ex) <= self.align_deadband and span_x > self.done_span_thresh:
                self.publish_cmd('STOP')
                self.state = State.WAIT_CONFIRM
                self.wait_start_time = time.time()
                self.get_logger().info('STATE=WAIT_CONFIRM')
                return

            if ex < -self.align_deadband:
                self.publish_cmd('LEFT_SLOW')
            elif ex > self.align_deadband:
                self.publish_cmd('RIGHT_SLOW')
            else:
                self.publish_cmd('FORWARD_SLOW')
            return

        # 4. WAIT_CONFIRM
        if self.state == State.WAIT_CONFIRM:
            self.publish_cmd('STOP')

            if self.wait_start_time is not None:
                if time.time() - self.wait_start_time > self.wait_timeout:
                    self.state = State.SAFE_STOP
                    self.get_logger().info('WAIT_CONFIRM timeout (relaxed). STATE=SAFE_STOP')
            return

        # 5. DELIVERY_DONE
        if self.state == State.DELIVERY_DONE:
            self.publish_cmd('STOP')

            if self.target_id != 0:
                self.target_id = 0
                self.current_tag = None
                self.last_seen_time = None
                self.return_start_time = time.time()
                self.state = State.RETURN_HOME
                self.get_logger().info('STATE=RETURN_HOME')
            else:
                self.state = State.IDLE
                self.get_logger().info('STATE=IDLE')
            return

        # 6. RETURN_HOME
        if self.state == State.RETURN_HOME:
            if self.current_tag is None:
                self.publish_cmd('STOP')

                # 返航阶段也分两类：
                # 1）曾经看见过 home 牌，后来持续丢牌超过 6s
                # 2）返航开始后一直没看见 home 牌，超过 8s
                if self.tag_lost() or self.return_search_too_long():
                    self.state = State.SAFE_STOP
                    self.get_logger().info('Home search timeout in RETURN_HOME. STATE=SAFE_STOP')
                return

            ex = self.current_tag['ex']
            span_x = self.current_tag['span_x']

            if abs(ex) <= self.align_deadband and span_x > self.done_span_thresh:
                self.publish_cmd('STOP')
                self.state = State.IDLE
                self.get_logger().info('Home reached. STATE=IDLE')
                return

            if ex < -self.align_deadband:
                self.publish_cmd('LEFT_SLOW')
            elif ex > self.align_deadband:
                self.publish_cmd('RIGHT_SLOW')
            else:
                self.publish_cmd('FORWARD_SLOW')
            return

        # 7. SAFE_STOP
        if self.state == State.SAFE_STOP:
            self.publish_cmd('STOP')
            return


def main(args=None):
    rclpy.init(args=args)
    node = MainStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
