#!/usr/bin/env python3
"""人脸出现语音问好节点

订阅 /face_id/event（face_retina_node 发出的“出现”事件）：
  - known:<姓名>  → 播报「你好，<姓名>」
  - unknown       → 播报「你好，你是谁啊？」

TTS 走 HA 合成 + 本地缓存（tts_cache.py，默认 ~/.workmate_tts_cache）：
同文本第二次起直接播本地缓存 wav，不再访问网络。
"""
import os
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from workmate_control.tts_cache import speak_cached

ALLOWED_EXPR = {
    "idle", "happy", "sad", "surprised", "angry", "confused",
    "sleep", "loading", "listening", "seek", "speaking",
}


class FaceGreeter(Node):
    def __init__(self):
        super().__init__("face_greeter_node")
        self.declare_parameter("event_topic", "/face_id/event")
        self.declare_parameter("known_greeting", "你好，{name}")
        self.declare_parameter("unknown_greeting", "你好，你是谁啊？")
        self.declare_parameter("ha_url", "http://homeassistant.local:8123/")
        self.declare_parameter("ha_token_file", os.path.expanduser("~/secrets/ha.token"))
        self.declare_parameter("tts_platform", "cloud")
        self.declare_parameter("tts_language", "zh-CN")
        self.declare_parameter("tts_voice", "YunxiaNeural||cheerful")
        self.declare_parameter("player", "ffplay")  # ffplay(直放原始音频/默认)；paplay/aplay 仅适合 wav
        self.declare_parameter("aplay_device", "default")
        self.declare_parameter("tts_cache_dir", os.path.expanduser("~/.workmate_tts_cache"))

        self.known_greeting = str(self.get_parameter("known_greeting").value)
        self.unknown_greeting = str(self.get_parameter("unknown_greeting").value)
        self.ha_url = str(self.get_parameter("ha_url").value).rstrip("/")
        self.ha_token_file = str(self.get_parameter("ha_token_file").value)
        self.tts_platform = str(self.get_parameter("tts_platform").value)
        self.tts_language = str(self.get_parameter("tts_language").value)
        self.tts_voice = str(self.get_parameter("tts_voice").value)
        self.player = str(self.get_parameter("player").value)
        self.aplay_device = str(self.get_parameter("aplay_device").value)
        self.tts_cache_dir = os.path.expanduser(str(self.get_parameter("tts_cache_dir").value))
        self.ha_token = self._read_token()

        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.sub_event = self.create_subscription(
            String, str(self.get_parameter("event_topic").value), self.on_event, 10)
        self._queue = queue.Queue()
        self._worker = threading.Thread(
            target=self._loop, daemon=True, name="face_greeter_worker")
        self._worker.start()
        self.get_logger().info(
            "🗣️ face_greeter 就绪：known='%s' unknown='%s' cache=%s" % (
                self.known_greeting, self.unknown_greeting, self.tts_cache_dir))

    def _read_token(self):
        try:
            with open(self.ha_token_file, "r", encoding="utf-8") as f:
                return f.read().strip()
        except OSError as e:
            self.get_logger().error(
                "读取 HA token 失败 %s: %s（仅能播放已缓存语音）" % (self.ha_token_file, e))
            return ""

    def _expr(self, name):
        if name not in ALLOWED_EXPR:
            return
        m = String()
        m.data = name
        self.pub_expr.publish(m)

    def on_event(self, msg):
        data = str(msg.data).strip()
        if not data:
            return
        if data.startswith("known:"):
            name = data[len("known:"):].strip()
            if not name:
                return
            text = self.known_greeting.format(name=name)
        elif data == "unknown":
            text = self.unknown_greeting
        else:
            return
        if not text:
            return
        self.get_logger().info("🔔 事件 %s -> 问好: %s" % (data, text))
        self._queue.put(text)

    def _loop(self):
        while rclpy.ok():
            try:
                text = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._speak(text)
            except Exception as e:  # pragma: no cover
                self.get_logger().error("问好异常: %s" % e)

    def _speak(self, text):
        # 播放期间切说话表情并每 0.4s 续发，压过 gaze 的 10s 表情心跳
        self._expr("speaking")
        stop = threading.Event()

        def _keep():
            while not stop.wait(0.4):
                self._expr("speaking")

        threading.Thread(target=_keep, daemon=True).start()
        try:
            ok, _cached = speak_cached(
                text,
                ha_url=self.ha_url,
                ha_token=self.ha_token,
                platform=self.tts_platform,
                language=self.tts_language,
                voice=self.tts_voice,
                player=self.player,
                aplay_device=self.aplay_device,
                cache_dir=self.tts_cache_dir,
                logger=self.get_logger(),
            )
        finally:
            stop.set()
        self._expr("listening" if ok else "confused")


def main(args=None):
    rclpy.init(args=args)
    node = FaceGreeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
