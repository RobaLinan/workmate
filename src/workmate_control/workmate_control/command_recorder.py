import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int16MultiArray
import collections
import time

class CommandRecorderNode(Node):
    def __init__(self):
        super().__init__('command_recorder_node')

        # --- 参数配置 ---
        self.declare_parameter('pre_roll_seconds', 0.8)    # 预录制时长
        self.declare_parameter('tail_silence_seconds', 1.2) # 结尾静音判定时长
        self.declare_parameter('wait_speech_seconds', 4.0)  # 唤醒后等待开口的最长时间
        self.declare_parameter('max_command_seconds', 15.0) # 单条指令最长录音

        self.pre_roll_len = int(16000 * self.get_parameter('pre_roll_seconds').value)
        self.tail_silence_limit = self.get_parameter('tail_silence_seconds').value
        self.wait_speech_seconds = self.get_parameter('wait_speech_seconds').value
        self.max_command_seconds = self.get_parameter('max_command_seconds').value

        # --- 缓冲区 ---
        # 预录制环形缓冲区：始终保存最近的一段音频
        self.pre_roll_buffer = collections.deque(maxlen=self.pre_roll_len)
        # 当前指令录制缓冲区
        self.recording_buffer = []

        # --- 状态变量 ---
        self.is_recording = False
        self.is_speaking = False
        self.wake_time = 0.0
        self.last_speech_time = 0.0

        # --- ROS 通信 ---
        # 订阅音频流
        self.sub_audio = self.create_subscription(
            Int16MultiArray, '/audio/raw', self.audio_callback, 50)
        
        # 订阅唤醒信号
        self.sub_wakeup = self.create_subscription(
            Bool, '/wake_word_detected', self.wakeup_callback, 10)
        
        # 订阅 VAD 信号
        self.sub_vad = self.create_subscription(
            Bool, '/mic/is_speaking', self.vad_callback, 10)

        # 发布完整指令音频
        self.pub_command = self.create_publisher(
            Int16MultiArray, '/audio/command', 10)

        self.get_logger().info("🎙️ 指令录音节点准备就绪，等待唤醒信号...")

    def vad_callback(self, msg):
        self.is_speaking = msg.data
        if self.is_speaking:
            self.last_speech_time = time.time()

    def wakeup_callback(self, msg):
        if msg.data and not self.is_recording:
            self.get_logger().info("👂 检测到唤醒，等待指令...")
            self.is_recording = True
            self.wake_time = time.time()
            self.last_speech_time = self.wake_time
            
            # 初始化录制缓冲区：先把预录制的内容塞进去
            self.recording_buffer = list(self.pre_roll_buffer)

    def audio_callback(self, msg):
        # 始终更新预录制缓冲区
        self.pre_roll_buffer.extend(msg.data)

        if self.is_recording:
            # 追加当前音频到指令包
            self.recording_buffer.extend(msg.data)
            now = time.time()
            rec_elapsed = now - self.wake_time

            # 兜底：长时间连续说话也截断
            if rec_elapsed > self.max_command_seconds:
                self.finish_recording()
                return

            # 唤醒后至少录满 wait_speech_seconds 再判停：
            # 舵机转动噪声会把 VAD 打热，若此时跟着 1.2s 静音就收尾，
            # 用户稍停一下再说指令就会被整段截掉
            if rec_elapsed < self.wait_speech_seconds:
                return

            # 检查是否应该停止录音：如果 VAD 为 False 且超时
            if not self.is_speaking:
                silence_duration = now - self.last_speech_time
                if silence_duration > self.tail_silence_limit:
                    self.finish_recording()

    def finish_recording(self):
        self.is_recording = False
        if len(self.recording_buffer) > 1600: # 至少录到 0.1秒才有意义
            self.get_logger().info(f"✅ 指令录制完成，长度: {len(self.recording_buffer)} 采样点")
            
            # 发布指令消息
            cmd_msg = Int16MultiArray()
            cmd_msg.data = self.recording_buffer
            self.pub_command.publish(cmd_msg)
        
        self.recording_buffer = []

def main():
    rclpy.init()
    node = CommandRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
