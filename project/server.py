from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from urllib.parse import urlparse
from datetime import datetime
import threading
import time


COMMAND_TIMEOUT_SEC = 1.0
HEARTBEAT_TIMEOUT_SEC = 3.0


robot_state = {
    "connected": True,

    # system mode
    "mode": "MANUAL",              # MANUAL / AUTO / EMERGENCY_STOP
    "state": "IDLE",               # IDLE / MANUAL_CONTROL / AUTO_RUNNING / RETURN_HOME / GO_NEXT_TAG / EMERGENCY_STOP / SAFETY_TIMEOUT

    # target information
    "target_id": 0,
    "next_target_id": 1,
    "tag_detected": False,

    # perception / navigation mock information
    "x_error": 0.0,
    "z_distance": 0.0,
    "nav_cmd": "STOP",

    # command information
    "last_cmd": "NONE",
    "current_task": "NONE",
    "emergency_stop": False,

    # safety information
    "heartbeat_enabled": False,
    "heartbeat_alive": False,
    "last_heartbeat_time": "",
    "last_manual_cmd_time": "",
    "command_timeout_sec": COMMAND_TIMEOUT_SEC,
    "heartbeat_timeout_sec": HEARTBEAT_TIMEOUT_SEC,
    "safety_message": "Safety monitor not started",

    # message
    "message": "Windows test server V0.4 is running",
    "last_update_time": ""
}


state_lock = threading.Lock()


def now_text():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def now_ts():
    return time.time()


def update_time():
    robot_state["last_update_time"] = now_text()


last_manual_cmd_ts = 0.0
last_heartbeat_ts = 0.0


def apply_stop(reason: str):
    robot_state["nav_cmd"] = "STOP"
    robot_state["last_cmd"] = "auto_stop"
    robot_state["state"] = "SAFETY_TIMEOUT"
    robot_state["current_task"] = "SAFETY_STOP"
    robot_state["message"] = reason
    robot_state["safety_message"] = reason
    update_time()


def safety_monitor_loop():
    global last_manual_cmd_ts, last_heartbeat_ts

    while True:
        time.sleep(0.2)

        with state_lock:
            if robot_state["emergency_stop"]:
                continue

            now = now_ts()

            # 1. 手动命令超时自动 STOP
            if robot_state["mode"] == "MANUAL" and robot_state["nav_cmd"] not in ["STOP", ""]:
                if last_manual_cmd_ts > 0 and now - last_manual_cmd_ts > COMMAND_TIMEOUT_SEC:
                    apply_stop(
                        f"Manual command timeout: no new command for {COMMAND_TIMEOUT_SEC:.1f}s, auto STOP"
                    )
                    print("[SAFETY] manual command timeout -> STOP")

            # 2. 心跳超时
            if robot_state["heartbeat_enabled"]:
                if last_heartbeat_ts > 0 and now - last_heartbeat_ts > HEARTBEAT_TIMEOUT_SEC:
                    robot_state["heartbeat_alive"] = False
                    robot_state["nav_cmd"] = "STOP"
                    robot_state["state"] = "SAFETY_TIMEOUT"
                    robot_state["current_task"] = "HEARTBEAT_TIMEOUT"
                    robot_state["message"] = (
                        f"Heartbeat timeout: no heartbeat for {HEARTBEAT_TIMEOUT_SEC:.1f}s"
                    )
                    robot_state["safety_message"] = robot_state["message"]
                    update_time()
                    print("[SAFETY] heartbeat timeout -> STOP")


class RobotServerHandler(BaseHTTPRequestHandler):
    def _send_json(self, data, status_code=200):
        body = json.dumps(data, ensure_ascii=False, indent=2).encode("utf-8")

        self.send_response(status_code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)
        self.close_connection = True

    def _read_json_body(self):
        content_length = int(self.headers.get("Content-Length", 0))
        if content_length <= 0:
            return {}

        body = self.rfile.read(content_length).decode("utf-8")
        if not body.strip():
            return {}

        return json.loads(body)

    def do_GET(self):
        path = urlparse(self.path).path

        with state_lock:
            if path == "/api/status":
                self._send_json(robot_state)

            elif path == "/api/identify":
                self._send_json({
                    "device": "RDK_X5_CAR_MOCK",
                    "ip_source": "windows_test_server",
                    "port": 8000,
                    "version": "v0.4",
                    "features": [
                        "status",
                        "manual_cmd",
                        "emergency_stop",
                        "clear_emergency_stop",
                        "set_target",
                        "start_task",
                        "return_home",
                        "next_tag",
                        "set_mode",
                        "heartbeat",
                        "set_heartbeat",
                        "safety_status",
                        "command_timeout"
                    ]
                })

            elif path == "/api/safety_status":
                self._send_json({
                    "ok": True,
                    "type": "safety_status",
                    "state": robot_state
                })

            else:
                self._send_json({
                    "error": "Not found",
                    "path": path
                }, status_code=404)

    def do_POST(self):
        global last_manual_cmd_ts, last_heartbeat_ts

        path = urlparse(self.path).path

        try:
            data = self._read_json_body()

            with state_lock:
                # 1. 手动控制
                if path == "/api/manual_cmd":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear emergency stop before manual control.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    cmd = data.get("cmd", "stop")
                    speed = data.get("speed", "low")
                    duration_ms = int(data.get("duration_ms", 300))

                    allowed_cmds = ["forward", "backward", "left", "right", "stop"]

                    if cmd not in allowed_cmds:
                        self._send_json({
                            "ok": False,
                            "error": f"Invalid cmd: {cmd}",
                            "allowed_cmds": allowed_cmds
                        }, status_code=400)
                        return

                    robot_state["mode"] = "MANUAL"
                    robot_state["state"] = "MANUAL_CONTROL"
                    robot_state["last_cmd"] = cmd
                    robot_state["current_task"] = "MANUAL_CONTROL"
                    robot_state["nav_cmd"] = cmd.upper()
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = f"Manual command received: {cmd}, speed={speed}, duration={duration_ms}ms"
                    robot_state["last_manual_cmd_time"] = now_text()
                    robot_state["safety_message"] = "Manual command accepted"
                    update_time()

                    last_manual_cmd_ts = now_ts()

                    print(f"[MANUAL_CMD] cmd={cmd}, speed={speed}, duration_ms={duration_ms}")

                    self._send_json({
                        "ok": True,
                        "type": "manual_cmd",
                        "cmd": cmd,
                        "speed": speed,
                        "duration_ms": duration_ms,
                        "state": robot_state
                    })

                # 2. 急停
                elif path == "/api/emergency_stop":
                    robot_state["mode"] = "EMERGENCY_STOP"
                    robot_state["state"] = "EMERGENCY_STOP"
                    robot_state["last_cmd"] = "emergency_stop"
                    robot_state["current_task"] = "EMERGENCY_STOP"
                    robot_state["nav_cmd"] = "STOP"
                    robot_state["emergency_stop"] = True
                    robot_state["message"] = "Emergency stop triggered from APP"
                    robot_state["safety_message"] = "Emergency stop is active"
                    update_time()

                    print("[EMERGENCY_STOP] emergency stop triggered")

                    self._send_json({
                        "ok": True,
                        "type": "emergency_stop",
                        "state": robot_state
                    })

                # 3. 清除急停
                elif path == "/api/clear_emergency_stop":
                    robot_state["mode"] = "MANUAL"
                    robot_state["state"] = "IDLE"
                    robot_state["last_cmd"] = "clear_emergency_stop"
                    robot_state["current_task"] = "NONE"
                    robot_state["nav_cmd"] = "STOP"
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = "Emergency stop cleared. System returned to MANUAL IDLE."
                    robot_state["safety_message"] = "Emergency stop cleared"
                    update_time()

                    print("[CLEAR_EMERGENCY_STOP] emergency stop cleared")

                    self._send_json({
                        "ok": True,
                        "type": "clear_emergency_stop",
                        "state": robot_state
                    })

                # 4. 设置目标 Tag
                elif path == "/api/set_target":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear it first.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    target_id = int(data.get("target_id", 0))

                    if target_id < 0 or target_id > 9:
                        self._send_json({
                            "ok": False,
                            "error": f"Invalid target_id: {target_id}. Allowed range: 0-9"
                        }, status_code=400)
                        return

                    robot_state["target_id"] = target_id
                    robot_state["last_cmd"] = f"set_target_{target_id}"
                    robot_state["current_task"] = "SET_TARGET"
                    robot_state["message"] = f"Target AprilTag set to Tag{target_id}"
                    update_time()

                    print(f"[SET_TARGET] target_id={target_id}")

                    self._send_json({
                        "ok": True,
                        "type": "set_target",
                        "target_id": target_id,
                        "state": robot_state
                    })

                # 5. 启动自动任务
                elif path == "/api/start_task":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear it first.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    target_id = int(data.get("target_id", robot_state["target_id"]))

                    robot_state["target_id"] = target_id
                    robot_state["mode"] = "AUTO"
                    robot_state["state"] = "AUTO_RUNNING"
                    robot_state["last_cmd"] = "start_task"
                    robot_state["current_task"] = f"GO_TO_TAG_{target_id}"
                    robot_state["nav_cmd"] = "AUTO_NAV"
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = f"Auto task started: go to Tag{target_id}"
                    update_time()

                    print(f"[START_TASK] target_id={target_id}")

                    self._send_json({
                        "ok": True,
                        "type": "start_task",
                        "target_id": target_id,
                        "state": robot_state
                    })

                # 6. 返回 Tag0
                elif path == "/api/return_home":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear it first.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    robot_state["target_id"] = 0
                    robot_state["mode"] = "AUTO"
                    robot_state["state"] = "RETURN_HOME"
                    robot_state["last_cmd"] = "return_home"
                    robot_state["current_task"] = "RETURN_TO_TAG_0"
                    robot_state["nav_cmd"] = "RETURN_HOME"
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = "Return home task started: go to Tag0"
                    update_time()

                    print("[RETURN_HOME] target_id=0")

                    self._send_json({
                        "ok": True,
                        "type": "return_home",
                        "target_id": 0,
                        "state": robot_state
                    })

                # 7. 前往下一个 Tag
                elif path == "/api/next_tag":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear it first.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    current_target = int(robot_state["target_id"])
                    next_target = int(data.get("next_target_id", current_target + 1))

                    if next_target < 0 or next_target > 9:
                        self._send_json({
                            "ok": False,
                            "error": f"Invalid next_target_id: {next_target}. Allowed range: 0-9"
                        }, status_code=400)
                        return

                    robot_state["next_target_id"] = next_target
                    robot_state["target_id"] = next_target
                    robot_state["mode"] = "AUTO"
                    robot_state["state"] = "GO_NEXT_TAG"
                    robot_state["last_cmd"] = "next_tag"
                    robot_state["current_task"] = f"GO_TO_NEXT_TAG_{next_target}"
                    robot_state["nav_cmd"] = "GO_NEXT_TAG"
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = f"Go to next AprilTag: Tag{next_target}"
                    update_time()

                    print(f"[NEXT_TAG] next_target_id={next_target}")

                    self._send_json({
                        "ok": True,
                        "type": "next_tag",
                        "next_target_id": next_target,
                        "state": robot_state
                    })

                # 8. 设置模式
                elif path == "/api/set_mode":
                    if robot_state["emergency_stop"]:
                        self._send_json({
                            "ok": False,
                            "error": "Emergency stop is active. Clear it first.",
                            "state": robot_state
                        }, status_code=409)
                        return

                    mode = str(data.get("mode", "MANUAL")).upper()

                    if mode not in ["MANUAL", "AUTO"]:
                        self._send_json({
                            "ok": False,
                            "error": f"Invalid mode: {mode}. Allowed modes: MANUAL / AUTO"
                        }, status_code=400)
                        return

                    robot_state["mode"] = mode
                    robot_state["state"] = "IDLE" if mode == "MANUAL" else "AUTO_READY"
                    robot_state["last_cmd"] = f"set_mode_{mode}"
                    robot_state["current_task"] = "NONE"
                    robot_state["nav_cmd"] = "STOP"
                    robot_state["emergency_stop"] = False
                    robot_state["message"] = f"Mode switched to {mode}"
                    update_time()

                    print(f"[SET_MODE] mode={mode}")

                    self._send_json({
                        "ok": True,
                        "type": "set_mode",
                        "mode": mode,
                        "state": robot_state
                    })

                # 9. 心跳
                elif path == "/api/heartbeat":
                    last_heartbeat_ts = now_ts()
                    robot_state["heartbeat_alive"] = True
                    robot_state["last_heartbeat_time"] = now_text()
                    robot_state["safety_message"] = "Heartbeat received"
                    update_time()

                    print("[HEARTBEAT] received")

                    self._send_json({
                        "ok": True,
                        "type": "heartbeat",
                        "state": robot_state
                    })

                # 10. 开关心跳监测
                elif path == "/api/set_heartbeat":
                    enabled = bool(data.get("enabled", False))
                    robot_state["heartbeat_enabled"] = enabled
                    robot_state["heartbeat_alive"] = False
                    robot_state["last_cmd"] = f"set_heartbeat_{enabled}"
                    robot_state["safety_message"] = f"Heartbeat monitor enabled={enabled}"
                    robot_state["message"] = robot_state["safety_message"]
                    update_time()

                    if enabled:
                        last_heartbeat_ts = now_ts()

                    print(f"[SET_HEARTBEAT] enabled={enabled}")

                    self._send_json({
                        "ok": True,
                        "type": "set_heartbeat",
                        "enabled": enabled,
                        "state": robot_state
                    })

                else:
                    self._send_json({
                        "error": "Not found",
                        "path": path
                    }, status_code=404)

        except Exception as e:
            self._send_json({
                "ok": False,
                "error_type": e.__class__.__name__,
                "error_message": str(e)
            }, status_code=500)

    def log_message(self, format, *args):
        print("[%s] %s" % (self.address_string(), format % args))


if __name__ == "__main__":
    monitor_thread = threading.Thread(target=safety_monitor_loop, daemon=True)
    monitor_thread.start()

    host = "0.0.0.0"
    port = 8000

    server = ThreadingHTTPServer((host, port), RobotServerHandler)
    print(f"Robot test server V0.4 running at http://{host}:{port}")
    print("GET  status          : http://127.0.0.1:8000/api/status")
    print("GET  identify        : http://127.0.0.1:8000/api/identify")
    print("GET  safety status   : http://127.0.0.1:8000/api/safety_status")
    print("POST manual          : http://127.0.0.1:8000/api/manual_cmd")
    print("POST emergency       : http://127.0.0.1:8000/api/emergency_stop")
    print("POST clear emergency : http://127.0.0.1:8000/api/clear_emergency_stop")
    print("POST set target      : http://127.0.0.1:8000/api/set_target")
    print("POST start task      : http://127.0.0.1:8000/api/start_task")
    print("POST return home     : http://127.0.0.1:8000/api/return_home")
    print("POST next tag        : http://127.0.0.1:8000/api/next_tag")
    print("POST set mode        : http://127.0.0.1:8000/api/set_mode")
    print("POST heartbeat       : http://127.0.0.1:8000/api/heartbeat")
    print("POST set heartbeat   : http://127.0.0.1:8000/api/set_heartbeat")
    server.serve_forever()