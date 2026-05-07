import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int16MultiArray
import numpy as np
import openwakeword
from openwakeword.model import Model

class WakeWordNode(Node):
    def __init__(self):
        super().__init__('wakeword_node')
        
        # 可选：下载预训练模型 (第一次运行如果找不到模型会自动下载)
        openwakeword.utils.download_models()
        
        # 初始化 openWakeWord 模型，这里我们用 hey_jarvis 测试
        self.get_logger().info("正在加载 openWakeWord 模型 'hey_jarvis'...")
        # 默认使用底层的 TFLite 引擎进行推理
        self.oww_model = Model(wakeword_models=['hey_jarvis']) 
        
        # 状态标志
        self.is_speaking = False
        self.is_awake = False
        
        # 订阅 VAD
        self.sub_vad = self.create_subscription(
            Bool, '/mic/is_speaking', self.vad_callback, 10)
            
        # 订阅你的 XVF3800 音频流
        self.sub_audio = self.create_subscription(
            Int16MultiArray, '/audio/raw', self.audio_callback, 50)
            
        # 发布唤醒事件
        self.pub_wakeup = self.create_publisher(Bool, '/wake_word_detected', 10)
        
        self.get_logger().info("🚀 openWakeWord 节点已启动，正在监听...")

    def vad_callback(self, msg):
        self.is_speaking = msg.data

    def audio_callback(self, msg):
        # 转换回 numpy 数组
        audio_chunk = np.array(msg.data, dtype=np.int16)
        
        # 送入模型推理 (每次塞入一小块音频，它内部会自动维护滑动窗口)
        prediction = self.oww_model.predict(audio_chunk)
        
        # prediction 是一个字典，例如 {'alexa': 0.85}
        for mdl_name, score in prediction.items():
            # openwakeword 的默认阈值通常在 0.5 左右比较灵敏，可以根据实测调整
            if score > 0.5 and not self.is_awake:
                self.trigger_wakeup(mdl_name, score)

    def trigger_wakeup(self, mdl_name, score):
        self.get_logger().info(f"🟢 触发唤醒! [{mdl_name}] 置信度: {score:.3f}")
        self.is_awake = True
        
        wakeup_msg = Bool()
        wakeup_msg.data = True
        self.pub_wakeup.publish(wakeup_msg)
        
        # 设置 2 秒的冷却时间 (Debounce)，防止一句话连续触发多次
        self.timer = self.create_timer(2.0, self.reset_wakeup_state)
        
    def reset_wakeup_state(self):
        self.is_awake = False
        self.timer.cancel()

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

if __name__ == '__main__':
    main()
