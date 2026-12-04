import collections
import time

import numpy as np
import openwakeword
import rclpy
from openwakeword.model import Model
from rclpy.node import Node
from std_msgs.msg import Bool, Int16MultiArray


class WakeWordNode(Node):
    """openWakeWord 唤醒词检测，VAD 门控版：
    静默时不跑模型（省 CPU、防环境声误触）；语音段起点用预录缓冲补喂，
    说话结束后再跟随 vad_hold_s 秒，覆盖词尾。"""

    def __init__(self):
        super().__init__("wakeword_node")

        self.declare_parameter("wake_model", "hey_jarvis")
        self.declare_parameter("wake_threshold", 0.5)
        self.declare_parameter("vad_gate", True)
        self.declare_parameter("vad_hold_s", 0.5)
        model_name = str(self.get_parameter("wake_model").value)
        self.wake_threshold = float(self.get_parameter("wake_threshold").value)
        self.vad_gate = bool(self.get_parameter("vad_gate").value)
        self.vad_hold_s = float(self.get_parameter("vad_hold_s").value)

        # 可选：下载预训练模型（第一次运行如果找不到模型会自动下载）
        openwakeword.utils.download_models()

        self.get_logger().info(f"正在加载 openWakeWord 模型 '{model_name}'...")
        self.oww_model = Model(wakeword_models=[model_name])

        self.is_speaking = False
        self.is_awake = False
        self.last_speech_t = 0.0
        self.last_vad_rx = 0.0
        self.was_gated_on = False
        # 预录缓冲：进入语音段时补喂，避免丢词头（1024 样点 ≈ 64ms/块）
        self.preroll = collections.deque(maxlen=12)
        self.timer = None

        self.sub_vad = self.create_subscription(
            Bool, "/mic/is_speaking", self.vad_callback, 10)
        self.sub_audio = self.create_subscription(
            Int16MultiArray, "/audio/raw", self.audio_callback, 50)
        self.pub_wakeup = self.create_publisher(Bool, "/wake_word_detected", 10)

        self.get_logger().info(
            f"🚀 openWakeWord 已启动（vad_gate={self.vad_gate} hold={self.vad_hold_s}s "
            f"threshold={self.wake_threshold}），正在监听...")

    def vad_callback(self, msg):
        self.last_vad_rx = time.monotonic()
        self.is_speaking = msg.data
        if msg.data:
            self.last_speech_t = time.monotonic()

    def audio_callback(self, msg):
        audio_chunk = np.array(msg.data, dtype=np.int16)

        now = time.monotonic()
        # VAD 节点掉线时（2s 无消息）退化为常开推理，避免唤醒彻底失效
        vad_alive = (now - self.last_vad_rx) < 2.0
        if not self.vad_gate or not vad_alive:
            self._infer(audio_chunk)
            return

        gated_on = self.is_speaking or (now - self.last_speech_t) < self.vad_hold_s

        if gated_on and not self.was_gated_on:
            # 语音段开始：先用预录缓冲补喂词头
            for c in self.preroll:
                self._infer(c)
            self.preroll.clear()
        self.was_gated_on = gated_on

        if gated_on:
            self._infer(audio_chunk)
        else:
            self.preroll.append(audio_chunk)

    def _infer(self, chunk):
        prediction = self.oww_model.predict(chunk)
        for mdl_name, score in prediction.items():
            if score > self.wake_threshold and not self.is_awake:
                self.trigger_wakeup(mdl_name, score)

    def trigger_wakeup(self, mdl_name, score):
        self.get_logger().info(f"🟢 触发唤醒! [{mdl_name}] 置信度: {score:.3f}")
        self.is_awake = True
        wakeup_msg = Bool()
        wakeup_msg.data = True
        self.pub_wakeup.publish(wakeup_msg)

        # 2 秒冷却，防止一句话连续触发多次
        if self.timer is not None:
            self.timer.cancel()
        self.timer = self.create_timer(2.0, self.reset_wakeup_state)

    def reset_wakeup_state(self):
        self.is_awake = False
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None


def main(args=None):
    rclpy.init(args=args)
    node = WakeWordNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
