import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, String
import numpy as np
import wave
import time
import threading
import dashscope
from dashscope.audio.asr import Recognition, RecognitionCallback, RecognitionResult

# 1. 静默回调：剥离所有乱码和中间过程
class WorkmateASRCallback(RecognitionCallback):
    def __init__(self, logger):
        self.logger = logger
        self.final_text = ""
        self.has_error = False
        self.done_event = threading.Event()

    def on_event(self, result: RecognitionResult) -> None:
        # 💡 核心改动：只默默记录最新的文本，绝对不打印中间的“瞎猜”过程
        sentence = result.get_sentence()
        if sentence and 'text' in sentence:
            self.final_text = sentence['text']

    def on_complete(self) -> None:
        # 彻底识别完了，才放行
        self.done_event.set()

    def on_close(self) -> None:
        self.done_event.set()

    def on_error(self, message: str) -> None:
        self.logger.error(f"❌ 阿里云底层报错: {message}")
        self.has_error = True
        self.done_event.set()

# 2. ROS 2 主节点
class DashScopeASRNode(Node):
    def __init__(self):
        super().__init__('asr_node')

        self.declare_parameter('api_key', 'YOUR_DASHSCOPE_API_KEY')
        dashscope.api_key = self.get_parameter('api_key').value

        self.wav_path = '/dev/shm/temp_command.wav'

        self.sub_command = self.create_subscription(
            Int16MultiArray, '/audio/command', self.audio_callback, 10)
        self.pub_intent = self.create_publisher(String, '/voice/user_intent', 10)

        self.get_logger().info("🚀 DashScope (Paraformer) 静默识别节点已启动，待命中...")

    def audio_callback(self, msg):
        start_time = time.time()
        
        if not msg.data:
            return

        self.get_logger().info(f"🎙️ 接收到指令音频 (长度: {len(msg.data)}), 正在静默上传处理中...")

        try:
            # 1. 写入内存盘
            audio_data = np.array(msg.data, dtype=np.int16)
            with wave.open(self.wav_path, 'wb') as wf:
                wf.setnchannels(1)
                wf.setsampwidth(2)
                wf.setframerate(16000)
                wf.writeframes(audio_data.tobytes())

            # 2. 依然使用流式模型，但我们在前端表现得像同步文件处理一样
            callback_handler = WorkmateASRCallback(self.get_logger())
            recognition = Recognition(model='paraformer-realtime-v2',
                                      format='wav',
                                      sample_rate=16000,
                                      callback=callback_handler)

            recognition.start()
            
            with open(self.wav_path, 'rb') as f:
                while True:
                    chunk = f.read(3200)
                    if not chunk:
                        break
                    recognition.send_audio_frame(chunk)
            
            recognition.stop()

            # 3. 阻塞等待，给用户一种“正在处理完整文件”的体验
            is_completed = callback_handler.done_event.wait(timeout=10.0)

            if not is_completed:
                self.get_logger().warn("⚠️ 识别超时：10秒内未收到完整响应。")
                return

            # 4. 最终一锤定音的结算输出
            if not callback_handler.has_error and callback_handler.final_text:
                cost_time = time.time() - start_time
                self.get_logger().info(f"🟢 最终识别成功: [{callback_handler.final_text}] (总耗时: {cost_time:.2f}s)")
                
                msg_out = String()
                msg_out.data = callback_handler.final_text
                self.pub_intent.publish(msg_out)
            elif not callback_handler.has_error:
                self.get_logger().warn("⚠️ 识别结束，但文本为空（可能全是静音或白噪音）。")

        except Exception as e:
            self.get_logger().error(f"❌ 节点发生严重异常: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = DashScopeASRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
