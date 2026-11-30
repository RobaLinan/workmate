#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
🦐 VAD直通指令录音节点 (替代原 command_recorder)
无需唤醒词，VAD检测到说话即开始录制，静音则截断送ASR

与原版区别:
  1. 不再依赖 /wake_word_detected，纯VAD触发
  2. 最小录音长度 0.3秒（过滤短噪音）
  3. 冷却1秒（防止重复触发）
  4. 保留预录制缓冲（0.5秒回溯）
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int16MultiArray
import collections
import time


class VadCommandRecorderNode(Node):
    def __init__(self):
        super().__init__('vad_command_recorder_node')

        # --- 参数 ---
        self.declare_parameter('pre_roll_seconds', 0.5)
        self.declare_parameter('tail_silence_seconds', 1.0)
        self.declare_parameter('min_recording_seconds', 0.3)
        self.declare_parameter('cooldown_seconds', 1.0)

        self.pre_roll_len = int(16000 * self.get_parameter('pre_roll_seconds').value)
        self.tail_silence_limit = self.get_parameter('tail_silence_seconds').value
        self.min_recording_samples = int(16000 * self.get_parameter('min_recording_seconds').value)
        self.cooldown_seconds = self.get_parameter('cooldown_seconds').value

        # --- 缓冲区 ---
        self.pre_roll_buffer = collections.deque(maxlen=self.pre_roll_len)
        self.recording_buffer = []

        # --- 状态 ---
        self.is_recording = False
        self.is_speaking = False
        self.last_speech_time = 0.0
        self.last_send_time = 0.0  # 冷却计时

        # --- ROS ---
        self.sub_audio = self.create_subscription(
            Int16MultiArray, '/audio/raw', self.audio_callback, 50)

        self.sub_vad = self.create_subscription(
            Bool, '/mic/is_speaking', self.vad_callback, 10)

        self.pub_command = self.create_publisher(
            Int16MultiArray, '/audio/command', 10)

        self.get_logger().info("🎙️ VAD直通录音节点已启动（无需唤醒词）")

    def vad_callback(self, msg):
        was_speaking = self.is_speaking
        self.is_speaking = msg.data

        if self.is_speaking:
            self.last_speech_time = time.time()

            # 🆕 开始说话时自动开始录制（不等待唤醒词）
            if not self.is_recording:
                # 冷却检查：防止刚发完又触发
                if time.time() - self.last_send_time < self.cooldown_seconds:
                    return
                self.is_recording = True
                self.recording_buffer = list(self.pre_roll_buffer)

    def audio_callback(self, msg):
        # 始终更新预录制缓冲区
        self.pre_roll_buffer.extend(msg.data)

        if self.is_recording:
            self.recording_buffer.extend(msg.data)

            # 静音超时 → 结束录制
            if not self.is_speaking:
                silence_duration = time.time() - self.last_speech_time
                if silence_duration > self.tail_silence_limit:
                    self.finish_recording()

    def finish_recording(self):
        self.is_recording = False

        if len(self.recording_buffer) < self.min_recording_samples:
            # 太短，丢弃
            self.get_logger().debug(f"🗑️ 录音太短 {len(self.recording_buffer)}采样，丢弃")
            self.recording_buffer = []
            return

        self.get_logger().info(f"✅ VAD指令录制完成: {len(self.recording_buffer)}采样 ({len(self.recording_buffer)/16000:.1f}s)")

        cmd_msg = Int16MultiArray()
        cmd_msg.data = self.recording_buffer
        self.pub_command.publish(cmd_msg)

        self.last_send_time = time.time()
        self.recording_buffer = []


def main():
    rclpy.init()
    node = VadCommandRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
