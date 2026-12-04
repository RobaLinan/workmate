import rclpy
from rclpy.node import Node
import pyaudio
import numpy as np
import threading
import time

from std_msgs.msg import Int16MultiArray


class XVF3800AudioNode(Node):
    """XVF3800 单声道音频采集。

    USB 设备启动后可能重新枚举，旧 ALSA 句柄会让 PortAudio 读线程静默停摆
    （busy-spin 且不再产生数据），所以：
    - 采集线程负责打开/读取设备，出错即关闭重开；
    - 看门狗定时检查“最近一次成功发布”，3 秒无数据就强制打断读线程重开。
    """

    def __init__(self):
        super().__init__('xvf3800_audio_node')
        self.pub = self.create_publisher(Int16MultiArray, '/audio/raw', 10)

        self.CHUNK = 1024
        self.FORMAT = pyaudio.paInt16
        self.CHANNELS = 2
        self.RATE = 16000

        self.p = pyaudio.PyAudio()
        self.stream = None
        self.last_ok_t = time.monotonic()

        self.is_running = True
        self.audio_thread = threading.Thread(target=self.audio_capture_loop)
        self.audio_thread.daemon = True
        self.audio_thread.start()
        self.create_timer(1.0, self.watchdog)

        self.get_logger().info("独立音频采集线程已启动（支持设备掉线自愈）。")

    def find_xvf3800_device(self):
        info = self.p.get_host_api_info_by_index(0)
        numdevices = info.get('deviceCount')
        for i in range(0, numdevices):
            device_info = self.p.get_device_info_by_host_api_device_index(0, i)
            if device_info.get('maxInputChannels') > 0 and 'XVF3800' in device_info.get('name'):
                return i
        return None

    def open_stream(self):
        idx = self.find_xvf3800_device()
        if idx is None:
            return False
        try:
            self.stream = self.p.open(
                format=self.FORMAT,
                channels=self.CHANNELS,
                rate=self.RATE,
                input=True,
                input_device_index=idx,
                frames_per_buffer=self.CHUNK
            )
            self.last_ok_t = time.monotonic()
            self.get_logger().info(f"成功开启 XVF3800 (Card {idx})，准备就绪...")
            return True
        except Exception as e:
            self.get_logger().warn(f"无法开启音频设备: {e}")
            self.stream = None
            return False

    def close_stream(self):
        stream, self.stream = self.stream, None
        if stream is not None:
            try:
                stream.stop_stream()
            except Exception:
                pass
            try:
                stream.close()
            except Exception:
                pass

    def watchdog(self):
        if self.stream is not None and time.monotonic() - self.last_ok_t > 3.0:
            self.get_logger().warn("音频流 3 秒无数据，重建音频设备")
            self.close_stream()

    def audio_capture_loop(self):
        while rclpy.ok() and self.is_running:
            if self.stream is None:
                if not self.open_stream():
                    # 设备还在枚举/重连：重建 PyAudio 刷新设备列表，稍后重试
                    self.p.terminate()
                    self.p = pyaudio.PyAudio()
                    time.sleep(2.0)
                continue
            try:
                data = self.stream.read(self.CHUNK, exception_on_overflow=False)
                if not data:
                    raise RuntimeError("读到空帧")
                audio_data = np.frombuffer(data, dtype=np.int16)[0::self.CHANNELS]

                msg = Int16MultiArray()
                msg.data = audio_data.tolist()
                self.pub.publish(msg)
                self.last_ok_t = time.monotonic()
            except Exception as e:
                self.get_logger().warn(f"音频采集线程异常: {e}")
                self.close_stream()
                time.sleep(0.5)

    def cleanup(self):
        self.is_running = False
        if hasattr(self, 'audio_thread'):
            self.audio_thread.join(timeout=1.0)
        self.close_stream()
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
