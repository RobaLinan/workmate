import io
import os
import wave

import numpy as np
import requests
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, String


class HaCloudAsrNode(Node):
    """把 /audio/command 的 16k 单声道 PCM 发给 Home Assistant Cloud STT，
    识别文本发布到 /voice/user_intent（替代原 DashScope 实现）。"""

    def __init__(self):
        super().__init__("asr_node")

        self.declare_parameter("ha_url", "http://homeassistant.local:8123/")
        self.declare_parameter("ha_token_file", os.path.expanduser("~/secrets/ha.token"))
        self.declare_parameter("stt_entity", "stt.home_assistant_cloud")
        self.declare_parameter("language", "zh-CN")
        self.declare_parameter("timeout_s", 8.0)

        self.ha_url = str(self.get_parameter("ha_url").value).rstrip("/")
        self.stt_entity = str(self.get_parameter("stt_entity").value)
        self.language = str(self.get_parameter("language").value)
        self.timeout_s = float(self.get_parameter("timeout_s").value)
        token_file = str(self.get_parameter("ha_token_file").value)
        try:
            with open(token_file, "r", encoding="utf-8") as f:
                self.ha_token = f.read().strip()
        except OSError as e:
            self.get_logger().error(f"读取 HA token 失败: {e}")
            raise

        self.sub_command = self.create_subscription(
            Int16MultiArray, "/audio/command", self.audio_callback, 10)
        self.pub_intent = self.create_publisher(String, "/voice/user_intent", 10)
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)

        self.get_logger().info(
            f"🎙️ ASR(HA Cloud) 就绪: {self.ha_url} entity={self.stt_entity} lang={self.language}")

    def _pcm_to_wav(self, pcm_bytes: bytes, rate: int = 16000) -> bytes:
        buf = io.BytesIO()
        with wave.open(buf, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(pcm_bytes)
        return buf.getvalue()

    def _fail(self):
        m = String()
        m.data = "confused"
        self.pub_expr.publish(m)

    def audio_callback(self, msg: Int16MultiArray):
        if not msg.data:
            return
        pcm = np.asarray(msg.data, dtype=np.int16).tobytes()
        wav = self._pcm_to_wav(pcm)

        url = f"{self.ha_url}/api/stt/{self.stt_entity}"
        headers = {
            "Authorization": f"Bearer {self.ha_token}",
            "Content-Type": "audio/wav",
            # HA STT REST API 必需的元数据头（缺失会 400: Missing X-Speech-Content header）
            "X-Speech-Content": (
                "format=wav; codec=pcm; sample_rate=16000; bit_rate=16; "
                f"channel=1; language={self.language}"
            ),
        }
        try:
            resp = requests.post(url, params={"language": self.language},
                                 headers=headers, data=wav, timeout=self.timeout_s)
        except requests.RequestException as e:
            self.get_logger().error(f"HA STT 请求失败: {e}")
            self._fail()
            return

        if resp.status_code != 200:
            self.get_logger().error(f"HA STT HTTP {resp.status_code}: {resp.text[:200]}")
            self._fail()
            return

        try:
            text = (resp.json() or {}).get("text", "").strip()
        except ValueError:
            self.get_logger().error(f"HA STT 返回非 JSON: {resp.text[:200]}")
            self._fail()
            return

        if not text:
            self.get_logger().info("（STT 未识别到语音，忽略）")
            return

        self.get_logger().info(f"🗣️ 识别: {text}")
        out = String()
        out.data = text
        self.pub_intent.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = HaCloudAsrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
