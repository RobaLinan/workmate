import rclpy
from rclpy.node import Node
import pyaudio
import numpy as np
import threading
import time

# 换回 ROS 自带的原生消息类型，告别依赖地狱
from std_msgs.msg import Int16MultiArray

class XVF3800AudioNode(Node):
    def __init__(self):
        super().__init__('xvf3800_audio_node')
        self.pub = self.create_publisher(Int16MultiArray, '/audio/raw', 10)
        
        # 配置参数
        self.CHUNK = 1024
        self.FORMAT = pyaudio.paInt16
        self.CHANNELS = 2      
        self.RATE = 16000     
        
        self.p = pyaudio.PyAudio()
        self.DEVICE_INDEX = None
        retry_count = 0
        while self.DEVICE_INDEX is None and rclpy.ok():
            self.DEVICE_INDEX = self.find_xvf3800_device()
            if self.DEVICE_INDEX is None:
                retry_count += 1
                self.get_logger().warn(f"未找到 XVF3800，系统可能还在启动中... 第 {retry_count} 次重试 (5秒后)")
                time.sleep(5.0)

                # 需要重新实例化 PyAudio 才能刷新设备列表
                self.p.terminate()
                self.p = pyaudio.PyAudio()
        
        try:
            self.stream = self.p.open(
                format=self.FORMAT,
                channels=self.CHANNELS,
                rate=self.RATE,
                input=True,
                input_device_index=self.DEVICE_INDEX,
                frames_per_buffer=self.CHUNK
            )
            self.get_logger().info(f"成功开启 XVF3800 (Card {self.DEVICE_INDEX})，准备就绪...")
        except Exception as e:
            self.get_logger().error(f"无法开启音频设备: {e}")
            return

        # 👑 核心优化：启动独立的死循环采集线程 (再也不会卡死 ROS 了)
        self.is_running = True
        self.audio_thread = threading.Thread(target=self.audio_capture_loop)
        self.audio_thread.daemon = True 
        self.audio_thread.start()
        
        self.get_logger().info("独立音频采集线程已启动，ROS 主线程畅通无阻。")

    def find_xvf3800_device(self):
        info = self.p.get_host_api_info_by_index(0)
        numdevices = info.get('deviceCount')
        for i in range(0, numdevices):
            device_info = self.p.get_device_info_by_host_api_device_index(0, i)
            if device_info.get('maxInputChannels') > 0 and 'XVF3800' in device_info.get('name'):
                self.get_logger().info(f"自动发现目标麦克风: {device_info.get('name')} -> Device Index {i}")
                return i
        return None

    def audio_capture_loop(self):
        """完全独立的线程，紧跟硬件的节奏，不受 ROS 定时器干扰"""
        while rclpy.ok() and self.is_running:
            try:
                # print("尝试读取音频...")
                # 阻塞读取音频，现在不用怕阻塞了
                data = self.stream.read(self.CHUNK, exception_on_overflow=False)
                
                # 剥离出纯净单声道数据 (取左声道)
                audio_data = np.frombuffer(data, dtype=np.int16)[0::self.CHANNELS]
                
                # 发布原生数组消息
                msg = Int16MultiArray()
                msg.data = audio_data.tolist()
                self.pub.publish(msg)
                
            except Exception as e:
                self.get_logger().warn(f"音频采集线程异常: {e}")

    def cleanup(self):
        """优雅退出"""
        self.is_running = False
        if hasattr(self, 'audio_thread'):
            self.audio_thread.join(timeout=1.0)
        self.stream.stop_stream()
        self.stream.close()
        self.p.terminate()

def main():
    rclpy.init()
    node = XVF3800AudioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
