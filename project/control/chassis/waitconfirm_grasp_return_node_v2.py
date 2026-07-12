#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
waitconfirm_grasp_return_node_v2.py

自动闭环：
    robot_state=WAIT_CONFIRM
    -> OpenMV observe
    -> ROS service 调底盘 v
    -> OpenMV 调 u、抓取、后仰收纳
    -> 明确收到 RESULT OK + END
    -> 保持 WAIT_CONFIRM 再等待 post_stow_delay_s（默认20秒）
    -> 发布 /delivery_done=true
    -> 原 V16D 状态机切换 ID0 并返航

安全边界：
1. 不直接操作底盘 GPIO；
2. 底盘微调只通过 chassis_action_node 的 ROS service；
3. 只有 OpenMV 明确 RESULT OK 才启动20秒计时；
4. RESULT OK 在现有 OpenMV 主线中位于
   STEP_DIRECT_STOW_AFTER_PICK_WITH_OBJECT 和 stop_arm 之后；
5. 抓取失败时不发布 /delivery_done，状态机永久停留 WAIT_CONFIRM；
6. 20秒内状态若不再是 WAIT_CONFIRM，取消自动返航。
"""

import glob
import json
import os
import re
import threading
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

import serial


BAUD = 115200

V_LOW = 57
V_HIGH = 64
MAX_V_ADJUST_STEPS = 20

UV_RE = re.compile(
    r"CALIB_UV\s+u=\s*(\d+)\s+v=\s*(\d+)\s+w=\s*(\d+)\s+h=\s*(\d+)\s+pixels=\s*(\d+)"
)
GRASP_RESULT_RE = re.compile(
    r"CAR_BLUE_GRASP_FULL_VCOMP_RESULT\s+"
    r"(OK|FAIL_SCAN|FAIL_ALIGN|FAIL_V_UNCALIBRATED)"
)
GRASP_END_MARKER = "CAR_BLUE_GRASP_FULL_VCOMP_ONCE_END"


class WaitConfirmGraspReturnNode(Node):
    def __init__(self):
        super().__init__('waitconfirm_grasp_return_node')

        self.declare_parameter('post_stow_delay_s', 20.0)
        self.declare_parameter('auto_start', True)
        self.declare_parameter('openmv_port', '')
        self.declare_parameter('service_timeout_s', 5.0)
        self.declare_parameter('wait_confirm_stable_s', 1.0)

        self.post_stow_delay_s = float(
            self.get_parameter('post_stow_delay_s').value
        )
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.forced_openmv_port = str(
            self.get_parameter('openmv_port').value
        ).strip()
        self.service_timeout_s = float(
            self.get_parameter('service_timeout_s').value
        )
        self.wait_confirm_stable_s = float(
            self.get_parameter('wait_confirm_stable_s').value
        )

        self.current_robot_state = 'UNKNOWN'
        self.wait_confirm_since: Optional[float] = None
        self.worker_running = False
        self.completed_for_current_wait = False
        self.shutdown_event = threading.Event()
        self.worker_lock = threading.Lock()

        self.robot_state_sub = self.create_subscription(
            String,
            '/robot_state',
            self.robot_state_callback,
            10,
        )
        self.delivery_done_pub = self.create_publisher(
            Bool,
            '/delivery_done',
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            '/grasp_bridge_status',
            10,
        )

        self.forward_client = self.create_client(
            Trigger,
            '/grasp_v_forward_step',
        )
        self.backward_client = self.create_client(
            Trigger,
            '/grasp_v_backward_step',
        )

        self.timer = self.create_timer(0.2, self.supervisor_loop)

        self.publish_status('READY', detail='waiting for WAIT_CONFIRM')
        self.get_logger().info(
            'WaitConfirmGraspReturnNode V2 started. '
            f'auto_start={self.auto_start}, '
            f'post_stow_delay_s={self.post_stow_delay_s:.1f}s'
        )

    def publish_status(self, stage: str, ok=None, detail: str = '', **extra):
        payload = {
            'time': time.time(),
            'stage': stage,
            'robot_state': self.current_robot_state,
            'detail': detail,
        }
        if ok is not None:
            payload['ok'] = bool(ok)
        payload.update(extra)
        text = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f'GRASP_BRIDGE_STATUS {text}')

    def robot_state_callback(self, msg: String):
        new_state = msg.data.strip().upper()
        old_state = self.current_robot_state
        self.current_robot_state = new_state

        if new_state == 'WAIT_CONFIRM':
            if old_state != 'WAIT_CONFIRM':
                self.wait_confirm_since = time.time()
                self.completed_for_current_wait = False
                self.publish_status(
                    'WAIT_CONFIRM_ENTER',
                    detail='stable confirmation pending',
                )
        else:
            self.wait_confirm_since = None

    def supervisor_loop(self):
        if not self.auto_start:
            return
        if self.current_robot_state != 'WAIT_CONFIRM':
            return
        if self.completed_for_current_wait or self.worker_running:
            return
        if self.wait_confirm_since is None:
            self.wait_confirm_since = time.time()
            return
        if time.time() - self.wait_confirm_since < self.wait_confirm_stable_s:
            return

        with self.worker_lock:
            if self.worker_running:
                return
            self.worker_running = True

        thread = threading.Thread(
            target=self.run_grasp_worker,
            name='grasp-worker',
            daemon=True,
        )
        thread.start()

    def find_openmv_port(self) -> str:
        if self.forced_openmv_port:
            if not os.path.exists(self.forced_openmv_port):
                raise RuntimeError(
                    f'openmv_port does not exist: {self.forced_openmv_port}'
                )
            return self.forced_openmv_port

        ports = sorted(glob.glob('/dev/ttyACM*'))
        if not ports:
            raise RuntimeError('No /dev/ttyACM* found for OpenMV.')
        return ports[0]

    def open_openmv(self) -> serial.Serial:
        port = self.find_openmv_port()
        self.publish_status('OPENMV_OPEN', detail=port)
        ser = serial.Serial(port, BAUD, timeout=0.1)
        time.sleep(1.0)
        return ser

    @staticmethod
    def stop_openmv_script(ser: serial.Serial):
        ser.write(b'\x03\x03\r\n')
        ser.flush()
        time.sleep(0.6)
        try:
            ser.reset_input_buffer()
        except Exception:
            pass

    @staticmethod
    def send_repl_line(ser: serial.Serial, line: str):
        print(f'\n[RDK->OpenMV] {line}', flush=True)
        ser.write((line + '\r\n').encode('utf-8'))
        ser.flush()

    def stream_for_seconds(self, ser: serial.Serial, seconds: float) -> str:
        start = time.time()
        buf = ''
        while time.time() - start < seconds:
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            count = ser.in_waiting
            if count:
                text = ser.read(count).decode('utf-8', errors='ignore')
                buf += text
                print(text, end='', flush=True)
            else:
                time.sleep(0.03)
        return buf

    def run_observe_only(self, ser: serial.Serial):
        self.publish_status('OBSERVE_ONLY_START')
        self.stop_openmv_script(ser)
        self.send_repl_line(
            ser,
            'exec(open("car_observe_only_from_main.py").read())',
        )
        buf = self.stream_for_seconds(ser, 9.0)

        error_markers = (
            "Traceback (most recent call last)",
            "Failed to detect the image sensor",
            "image sensor is detached",
        )

        if any(marker in buf for marker in error_markers):
            raise RuntimeError(
                "OpenMV observe-only failed: image sensor initialization error"
            )

        self.publish_status('OBSERVE_ONLY_DONE', ok=True)

    def read_uv_once(self, ser: serial.Serial) -> Dict[str, int]:
        self.stop_openmv_script(ser)
        self.send_repl_line(
            ser,
            'exec(open("calib_uv_only.py").read())',
        )

        start = time.time()
        buf = ''
        uv = None

        while time.time() - start < 8.0:
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            count = ser.in_waiting
            if count:
                text = ser.read(count).decode('utf-8', errors='ignore')
                buf += text
                print(text, end='', flush=True)

                if (
                    "Failed to detect the image sensor" in buf
                    or "image sensor is detached" in buf
                ):
                    raise RuntimeError(
                        "OpenMV CALIB_UV failed: image sensor unavailable"
                    )

                match = UV_RE.search(buf)
                if match:
                    u, v, w, h, pixels = map(int, match.groups())
                    uv = {
                        'u': u,
                        'v': v,
                        'w': w,
                        'h': h,
                        'pixels': pixels,
                    }
                    break
            else:
                time.sleep(0.03)

        self.stop_openmv_script(ser)

        if uv is None:
            raise RuntimeError('Failed to read CALIB_UV from OpenMV.')

        self.publish_status('UV_READ', ok=True, uv=uv)
        return uv

    def call_step_service(self, direction: str):
        if direction == 'FORWARD':
            client = self.forward_client
            service_name = '/grasp_v_forward_step'
        elif direction == 'BACKWARD':
            client = self.backward_client
            service_name = '/grasp_v_backward_step'
        else:
            raise ValueError(f'unknown direction: {direction}')

        deadline = time.time() + self.service_timeout_s
        while not client.wait_for_service(timeout_sec=0.2):
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            if time.time() > deadline:
                raise RuntimeError(f'service unavailable: {service_name}')

        future = client.call_async(Trigger.Request())
        deadline = time.time() + self.service_timeout_s
        while not future.done():
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            if time.time() > deadline:
                raise RuntimeError(f'service timeout: {service_name}')
            time.sleep(0.02)

        response = future.result()
        if response is None:
            raise RuntimeError(f'empty response: {service_name}')
        if not response.success:
            raise RuntimeError(
                f'{service_name} rejected: {response.message}'
            )

        self.publish_status(
            'GRASP_V_STEP_DONE',
            ok=True,
            direction=direction,
            service_message=response.message,
        )

    def adjust_v_by_chassis(self, ser: serial.Serial) -> Dict[str, int]:
        self.publish_status(
            'V_ADJUST_START',
            detail=f'target=[{V_LOW},{V_HIGH}]',
        )

        for step in range(1, MAX_V_ADJUST_STEPS + 1):
            if self.current_robot_state != 'WAIT_CONFIRM':
                raise RuntimeError(
                    f'robot_state changed to {self.current_robot_state} '
                    'during v adjustment'
                )

            uv = self.read_uv_once(ser)
            value = uv['v']

            if V_LOW <= value <= V_HIGH:
                self.publish_status(
                    'V_ADJUST_DONE',
                    ok=True,
                    step=step,
                    uv=uv,
                )
                return uv

            if value < V_LOW:
                direction = 'FORWARD'
            else:
                direction = 'BACKWARD'

            self.publish_status(
                'V_ADJUST_STEP',
                step=step,
                direction=direction,
                uv=uv,
            )
            self.call_step_service(direction)
            time.sleep(0.5)

        uv = self.read_uv_once(ser)
        if not (V_LOW <= uv['v'] <= V_HIGH):
            raise RuntimeError(
                f'V adjust failed after {MAX_V_ADJUST_STEPS} steps: {uv}'
            )
        return uv

    def run_full_grasp(self, ser: serial.Serial) -> str:
        self.publish_status('FULL_GRASP_START')
        self.stop_openmv_script(ser)
        self.send_repl_line(
            ser,
            'exec(open("car_blue_grasp_full_vcomp_once.py").read())',
        )

        start = time.time()
        buf = ''

        while time.time() - start < 75.0:
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            count = ser.in_waiting
            if count:
                text = ser.read(count).decode('utf-8', errors='ignore')
                buf += text
                print(text, end='', flush=True)

                if GRASP_END_MARKER in buf:
                    matches = GRASP_RESULT_RE.findall(buf)
                    if not matches:
                        raise RuntimeError(
                            'OpenMV ended without recognized RESULT marker.'
                        )
                    result = matches[-1]
                    if result != 'OK':
                        raise RuntimeError(f'OpenMV grasp failed: {result}')

                    # 现有 OpenMV 主线中，RESULT OK 只会在
                    # STEP_DIRECT_STOW_AFTER_PICK_WITH_OBJECT 和 stop_arm 后打印。
                    self.publish_status(
                        'GRASP_OK_ARM_STOWED',
                        ok=True,
                        result=result,
                    )
                    return result
            else:
                time.sleep(0.03)

        raise RuntimeError('Full grasp program timeout.')

    def wait_post_stow_and_publish_delivery_done(self):
        delay = max(0.0, self.post_stow_delay_s)
        self.publish_status(
            'POST_STOW_DELAY_START',
            ok=True,
            delay_s=delay,
        )

        start = time.time()
        last_logged = None
        while time.time() - start < delay:
            if self.shutdown_event.is_set():
                raise RuntimeError('shutdown requested')
            if self.current_robot_state != 'WAIT_CONFIRM':
                raise RuntimeError(
                    f'robot_state changed to {self.current_robot_state} '
                    'during post-stow delay'
                )
            remain = int(delay - (time.time() - start) + 0.999)
            if remain != last_logged and (remain % 5 == 0 or remain <= 3):
                self.publish_status(
                    'POST_STOW_DELAY_COUNTDOWN',
                    remaining_s=max(0, remain),
                )
                last_logged = remain
            time.sleep(0.2)

        # 发布并等待状态机确认离开 WAIT_CONFIRM；最多重发3次。
        for attempt in range(1, 4):
            if self.current_robot_state != 'WAIT_CONFIRM':
                break
            self.delivery_done_pub.publish(Bool(data=True))
            self.publish_status(
                'DELIVERY_DONE_PUBLISHED',
                ok=True,
                attempt=attempt,
            )
            deadline = time.time() + 1.0
            while time.time() < deadline:
                if self.current_robot_state != 'WAIT_CONFIRM':
                    break
                time.sleep(0.05)
            if self.current_robot_state != 'WAIT_CONFIRM':
                break

        if self.current_robot_state == 'WAIT_CONFIRM':
            raise RuntimeError(
                '/delivery_done published but state remained WAIT_CONFIRM'
            )

        self.publish_status(
            'RETURN_TRIGGERED',
            ok=True,
            new_state=self.current_robot_state,
        )

    def run_grasp_worker(self):
        ser = None
        try:
            if self.current_robot_state != 'WAIT_CONFIRM':
                raise RuntimeError('worker started outside WAIT_CONFIRM')

            self.publish_status('GRASP_WORKER_START')
            ser = self.open_openmv()
            self.run_observe_only(ser)
            final_uv = self.adjust_v_by_chassis(ser)
            self.publish_status(
                'PRE_GRASP_READY',
                ok=True,
                uv=final_uv,
            )
            self.run_full_grasp(ser)
            self.wait_post_stow_and_publish_delivery_done()
            self.completed_for_current_wait = True
            self.publish_status('FULL_BRIDGE_PASS', ok=True)

        except Exception as exc:
            # 失败时绝不发布 delivery_done，状态机保持 WAIT_CONFIRM。
            self.completed_for_current_wait = True
            self.publish_status(
                'GRASP_BRIDGE_FAIL',
                ok=False,
                detail=f'{type(exc).__name__}: {exc}',
            )
            self.get_logger().error(
                f'GRASP BRIDGE FAILED; delivery_done not published: '
                f'{type(exc).__name__}: {exc}'
            )
        finally:
            if ser is not None:
                try:
                    self.stop_openmv_script(ser)
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass
            with self.worker_lock:
                self.worker_running = False

    def destroy_node(self):
        self.shutdown_event.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WaitConfirmGraspReturnNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
