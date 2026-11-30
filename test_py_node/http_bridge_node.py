#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
🦐 长脖虾 HTTP Bridge - 远程上身接口

在Firefly上运行，提供HTTP API让OpenClaw（Mac端）远程控制机器人。

端点:
  GET  /api/state      - 完整状态JSON
  GET  /api/image      - 最新摄像头画面 (JPEG)
  POST /api/command    - {"text": "指令文本"}  注入意图
  POST /api/direct     - {"joint1": 0.5, "move_time": 800}  直接控制关节
  POST /api/expression - {"expression": "happy"}  设置表情
  POST /api/tracking   - {"enable": true/false}  控制追踪
  POST /api/wake       - {}  模拟唤醒
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32
from sensor_msgs.msg import JointState, CompressedImage
import json
import time
import threading
import base64
from http.server import HTTPServer, BaseHTTPRequestHandler


# ============================================================
# ROS2 Bridge Node
# ============================================================
class HttpBridgeNode(Node):
    def __init__(self):
        super().__init__("http_bridge_node")

        # 缓存的状态
        self.state_lock = threading.Lock()
        self.joint_state = None  # JointState
        self.expression = "unknown"
        self.asr_text = ""
        self.asr_updated = 0.0
        self.is_speaking = False
        self.doa_angle = 180.0
        self.wake_detected = False
        self.wake_time = 0.0
        self.tracking_enabled = False
        self.last_image = None  # JPEG bytes
        self.last_image_time = 0.0
        self.target_altitude = 0.10

        # 订阅所有关键topic
        self.sub_joints = self.create_subscription(
            JointState, "/joint_states", self.on_joints, 10)

        self.sub_expr = self.create_subscription(
            String, "/robot/expression", self.on_expr, 10)

        self.sub_asr = self.create_subscription(
            String, "/voice/user_intent", self.on_asr, 10)

        self.sub_speaking = self.create_subscription(
            Bool, "/mic/is_speaking", self.on_speaking, 10)

        self.sub_doa = self.create_subscription(
            Float32, "/mic/doa_angle", self.on_doa, 10)

        self.sub_wake = self.create_subscription(
            Bool, "/wake_word_detected", self.on_wake, 10)

        self.sub_track = self.create_subscription(
            Bool, "/robot/is_tracking_person", self.on_track, 10)

        self.sub_image = self.create_subscription(
            CompressedImage, "/image_raw/compressed", self.on_image, 10)

        self.sub_altitude = self.create_subscription(
            Float32, "/target_altitude", self.on_altitude, 10)

        # 发布者
        self.pub_asr_inject = self.create_publisher(String, "/voice/user_intent", 10)
        self.pub_wake_inject = self.create_publisher(Bool, "/wake_word_detected", 10)
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.pub_track = self.create_publisher(Bool, "/robot/is_tracking_person", 10)
        self.pub_joint1 = self.create_publisher(Float32, "/cmd/joint1", 10)
        self.pub_altitude = self.create_publisher(Float32, "/target_altitude", 10)
        self.pub_movetime = self.create_publisher(Float32, "/cmd/move_time", 10)

        self.get_logger().info("🌐 HTTP Bridge 节点已启动")

    # ---- 回调 ----
    def on_joints(self, msg):
        with self.state_lock:
            self.joint_state = {
                "names": list(msg.name),
                "positions": list(msg.position),
                "velocities": list(msg.velocity) if msg.velocity else [],
                "timestamp": time.time(),
            }

    def on_expr(self, msg):
        with self.state_lock:
            self.expression = msg.data

    def on_asr(self, msg):
        with self.state_lock:
            self.asr_text = msg.data
            self.asr_updated = time.time()

    def on_speaking(self, msg):
        with self.state_lock:
            self.is_speaking = msg.data

    def on_doa(self, msg):
        with self.state_lock:
            if 0.0 < msg.data < 360.0:
                self.doa_angle = msg.data

    def on_wake(self, msg):
        with self.state_lock:
            self.wake_detected = msg.data
            if msg.data:
                self.wake_time = time.time()

    def on_track(self, msg):
        with self.state_lock:
            self.tracking_enabled = msg.data

    def on_image(self, msg):
        with self.state_lock:
            self.last_image = msg.data  # JPEG bytes
            self.last_image_time = time.time()

    def on_altitude(self, msg):
        with self.state_lock:
            if msg.data > 0.001:
                self.target_altitude = msg.data

    # ---- API 方法 ----
    def get_state(self):
        with self.state_lock:
            return {
                "joints": self.joint_state,
                "expression": self.expression,
                "asr_text": self.asr_text,
                "asr_age": time.time() - self.asr_updated if self.asr_updated else None,
                "is_speaking": self.is_speaking,
                "doa_angle": self.doa_angle,
                "wake_detected": self.wake_detected,
                "wake_age": time.time() - self.wake_time if self.wake_time else None,
                "tracking_enabled": self.tracking_enabled,
                "has_image": self.last_image is not None,
                "image_age": time.time() - self.last_image_time if self.last_image_time else None,
                "target_altitude": self.target_altitude,
            }

    def get_image(self):
        with self.state_lock:
            if self.last_image:
                return bytes(self.last_image)
        return None

    def inject_command(self, text: str):
        """注入指令文本"""
        msg = String(data=text)
        self.pub_asr_inject.publish(msg)
        self.get_logger().info(f"📨 注入指令: {text}")

    def inject_wake(self):
        """模拟唤醒词"""
        msg = Bool(data=True)
        self.pub_wake_inject.publish(msg)
        self.get_logger().info("📢 注入唤醒词")

    def direct_control(self, params: dict):
        """直接控制关节/高度"""
        if "move_time" in params:
            self.pub_movetime.publish(Float32(data=float(params["move_time"])))

        if "joint1" in params:
            self.pub_joint1.publish(Float32(data=float(params["joint1"])))

        if "altitude" in params:
            self.pub_altitude.publish(Float32(data=float(params["altitude"])))

        if "expression" in params:
            self.pub_expr.publish(String(data=params["expression"]))

        if "tracking" in params:
            self.pub_track.publish(Bool(data=bool(params["tracking"])))

        self.get_logger().info(f"🎮 直接控制: {params}")

    def set_expression(self, name: str):
        self.pub_expr.publish(String(data=name))

    def set_tracking(self, enable: bool):
        self.pub_track.publish(Bool(data=enable))


# ============================================================
# HTTP Request Handler
# ============================================================
class RobotAPIHandler(BaseHTTPRequestHandler):
    bridge: HttpBridgeNode = None  # 由外部注入

    def log_message(self, format, *args):
        pass  # 静默HTTP日志

    def _send_json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _send_error(self, msg, status=400):
        self._send_json({"error": msg}, status)

    def _read_body(self):
        length = int(self.headers.get("Content-Length", 0))
        if length == 0:
            return {}
        body = self.rfile.read(length)
        try:
            return json.loads(body.decode("utf-8"))
        except json.JSONDecodeError:
            return {}

    def do_GET(self):
        if self.path == "/api/state":
            if self.bridge:
                self._send_json(self.bridge.get_state())
            else:
                self._send_error("bridge not ready", 503)

        elif self.path == "/api/image":
            img = self.bridge.get_image() if self.bridge else None
            if img:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(img)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(img)
            else:
                self._send_error("no image available", 404)

        elif self.path == "/":
            self._send_json({
                "name": "长脖虾 HTTP Bridge",
                "version": "1.0",
                "endpoints": [
                    "GET  /api/state",
                    "GET  /api/image",
                    "POST /api/command",
                    "POST /api/direct",
                    "POST /api/expression",
                    "POST /api/tracking",
                    "POST /api/wake",
                ]
            })

        else:
            self._send_error("not found", 404)

    def do_POST(self):
        body = self._read_body()

        if self.path == "/api/command":
            text = body.get("text", "")
            if not text:
                self._send_error("missing 'text' field")
                return
            if self.bridge:
                self.bridge.inject_command(text)
                self._send_json({"status": "ok", "injected": text})

        elif self.path == "/api/wake":
            if self.bridge:
                self.bridge.inject_wake()
                self._send_json({"status": "ok", "action": "wake_injected"})

        elif self.path == "/api/direct":
            if not body:
                self._send_error("empty body")
                return
            if self.bridge:
                self.bridge.direct_control(body)
                self._send_json({"status": "ok", "params": body})

        elif self.path == "/api/expression":
            expr = body.get("expression", "")
            if not expr:
                self._send_error("missing 'expression' field")
                return
            if self.bridge:
                self.bridge.set_expression(expr)
                self._send_json({"status": "ok", "expression": expr})

        elif self.path == "/api/tracking":
            enable = body.get("enable", False)
            if self.bridge:
                self.bridge.set_tracking(enable)
                self._send_json({"status": "ok", "tracking": enable})

        else:
            self._send_error("not found", 404)

    def do_OPTIONS(self):
        self.send_response(200)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()


# ============================================================
# HTTP Server 线程
# ============================================================
class HttpBridgeServer:
    def __init__(self, bridge_node: HttpBridgeNode, port: int = 8765):
        self.bridge = bridge_node
        self.port = port
        self.server = None
        self.thread = None

    def start(self):
        RobotAPIHandler.bridge = self.bridge
        self.server = HTTPServer(("0.0.0.0", self.port), RobotAPIHandler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.bridge.get_logger().info(f"🌐 HTTP API 已启动: http://0.0.0.0:{self.port}")

    def stop(self):
        if self.server:
            self.server.shutdown()


def main(args=None):
    rclpy.init(args=args)

    bridge_node = HttpBridgeNode()
    http_server = HttpBridgeServer(bridge_node, port=8765)

    try:
        http_server.start()
        rclpy.spin(bridge_node)
    except KeyboardInterrupt:
        pass
    finally:
        http_server.stop()
        bridge_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
