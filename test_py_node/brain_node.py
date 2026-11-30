#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
🦐 长脖虾大脑节点 V4 - Brain Node
实习虾的物理身体控制器

限制:
  - DOA不可靠，所有声源定位功能已移除
  - 4轴锁定屏幕水平，不能抬头/低头
  - 只能旋转底座(joint1) + 切换表情 + 控制追踪

状态机: SLEEP → IDLE → LISTENING → THINKING → ACTING → IDLE
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32
from sensor_msgs.msg import JointState
import time
import math
import random
import re


class State:
    SLEEP = "sleep"
    IDLE = "idle"
    LISTENING = "listening"
    THINKING = "thinking"
    ACTING = "acting"


INTENT_PATTERNS = [
    # (正则, 意图名, 强制状态)
    # ⚠️ 顺序重要：停止类在追踪类前面
    (r"(停下|停止|别动|别跟|不要跟|取消|别.*追|不要.*追)", "track_stop", None),
    (r"(跟踪|追踪|跟着|找.*人|锁定)", "track_start", None),
    # 方向
    (r"(看.*(这边|这里|我|过来)|转.*过来|朝.*这边)", "look_at_me", None),
    (r"(左转|往左|左边|向左)", "turn_left", None),
    (r"(右转|往右|右边|向右)", "turn_right", None),
    (r"转.*(回|正|中间|前方)", "turn_center", None),
    # 表情
    (r"(开心|高兴|快乐|笑)", "expr_happy", None),
    (r"(难过|伤心|悲伤|哭)", "expr_sad", None),
    (r"(生气|愤怒|怒)", "expr_angry", None),
    (r"(困惑|疑惑|不懂|迷.*糊)", "expr_confused", None),
    (r"(吃惊|惊讶|吓.*跳)", "expr_surprised", None),
    # 状态
    (r"(睡觉|休息|睡吧|晚安|休眠)", "goto_sleep", State.SLEEP),
    (r"(醒来|起床|启动|醒醒|上班)", "wake_up", State.IDLE),
    # 扫描
    (r"(扫描|巡视|看看.*周围|环顾|到处.*看)", "scan", None),
    # 互动
    (r"(你好|嗨|嘿|hello|hi)", "greet", None),
    (r"(你是谁|你.*名字|叫什么)", "whoami", None),
]


class BrainNode(Node):
    def __init__(self):
        super().__init__("brain_node")

        self.declare_parameter("idle_timeout", 300.0)  # 5分钟无互动才睡觉
        self.declare_parameter("listening_timeout", 12.0)
        self.declare_parameter("scan_range", 1.2)
        self.idle_timeout = self.get_parameter("idle_timeout").value
        self.listening_timeout = self.get_parameter("listening_timeout").value
        self.scan_range = self.get_parameter("scan_range").value

        # 状态
        self.state = State.IDLE
        self.state_enter_time = self.get_clock().now()
        self.last_interaction = self.get_clock().now()

        # 传感器缓存
        self.current_joints = [0.0, 0.0, 0.0, 0.0]
        self.is_speaking = False
        self.tracking_enabled = False

        # 扫描
        self.is_scanning = False
        self.scan_start_time = None
        self._custom_expression = None

        # ==== 订阅 ====
        self.sub_wake = self.create_subscription(
            Bool, "/wake_word_detected", self.on_wake_word, 10)
        self.sub_asr = self.create_subscription(
            String, "/voice/user_intent", self.on_asr_result, 10)
        self.sub_joints = self.create_subscription(
            JointState, "/joint_states", self.on_joint_states, 10)
        # 🆕 relay: npu_tracker的拼写错误movetime → 正确的move_time
        self.sub_movetime = self.create_subscription(
            Float32, "/cmd/movetime", self.on_movetime, 10)

        # ==== 发布 ====
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.pub_track = self.create_publisher(Bool, "/robot/is_tracking_person", 10)
        self.pub_joint1 = self.create_publisher(Float32, "/cmd/joint1", 10)
        self.pub_movetime = self.create_publisher(Float32, "/cmd/move_time", 10)

        self._patrol_countdown = 45.0  # 自动巡视倒计时（秒）

        # ==== 定时器 ====
        self.main_timer = self.create_timer(0.5, self.main_loop)   # 2Hz 主循环
        self.idle_timer = self.create_timer(3.0, self.idle_behavior)  # 空闲小动作
        self.init_timer = self.create_timer(0.5, self.sync_init_state)

        self.get_logger().info("🦐 实习虾大脑V4已上线（无DOA/无抬头）")

    # ============================================================
    # 传感器回调
    # ============================================================
    def on_wake_word(self, msg: Bool):
        if msg.data and self.state in (State.IDLE, State.SLEEP):
            if self.state == State.SLEEP:
                self.get_logger().info("🌅 从睡眠中唤醒！")
                self._wake_up_animation()
            self.transition_to(State.LISTENING)

    def on_asr_result(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        self.get_logger().info(f"🎙️ ASR: [{text}]")
        self.last_interaction = self.get_clock().now()  # 说话算互动

        if self.state == State.THINKING:
            return
        # 🆕 SLEEP中收到任何语音都醒来，然后处理
        if self.state == State.SLEEP:
            self.get_logger().info("🌅 语音唤醒！")
            self._wake_up_animation()
            self.transition_to(State.LISTENING)
            self._process_intent(text)
            return
        self._process_intent(text)

    def on_joint_states(self, msg: JointState):
        try:
            for i, name in enumerate(["joint1", "joint2", "joint3", "joint4"]):
                idx = msg.name.index(name)
                self.current_joints[i] = msg.position[idx]
        except (ValueError, IndexError):
            pass

    def on_movetime(self, msg: Float32):
        """🆕 relay: npu_tracker的cmd/movetime → cmd/move_time"""
        self.pub_movetime.publish(msg)

    # ============================================================
    # 状态机
    # ============================================================
    def transition_to(self, new_state: str):
        old = self.state
        self.state = new_state
        self.state_enter_time = self.get_clock().now()
        self.get_logger().info(f"🔄 {old} → {new_state}")

        if new_state == State.SLEEP:
            self._disable_tracking()
            self._custom_expression = None
            self.is_scanning = False
            self.set_expression("sleep")
        elif new_state == State.IDLE:
            self.is_scanning = False
            if not self.tracking_enabled:
                self._enable_tracking()  # 🆕 进入IDLE自动开追踪
            if not self._custom_expression:
                self.set_expression("idle")
        elif new_state == State.LISTENING:
            self._custom_expression = None
            self.set_expression("listening")
        elif new_state == State.THINKING:
            self.set_expression("loading")
        elif new_state == State.ACTING:
            pass

    # ============================================================
    # 主循环
    # ============================================================
    def main_loop(self):
        now = self.get_clock().now()

        # 🆕 追踪状态心跳：每2秒重发
        self._main_tick = getattr(self, '_main_tick', 0) + 1
        if self._main_tick % 4 == 0:
            self.pub_track.publish(Bool(data=self.tracking_enabled))

        if self.state == State.LISTENING:
            elapsed = (now - self.state_enter_time).nanoseconds / 1e9
            if elapsed > self.listening_timeout:
                self.get_logger().info("⏰ 聆听超时")
                self.transition_to(State.IDLE)

        if self.state == State.IDLE:
            elapsed = (now - self.last_interaction).nanoseconds / 1e9
            if elapsed > self.idle_timeout:
                self.get_logger().info("😴 长时间无互动，进入睡眠")
                self.transition_to(State.SLEEP)
            # 🆕 自动巡视倒计时
            if not self.is_scanning and not self.tracking_enabled:
                self._patrol_countdown -= 0.5  # 主循环0.5s一次
                if self._patrol_countdown <= 0:
                    self._auto_patrol()

        # 非追踪动作超时（追踪模式下不下线，npu_tracker持续控制）
        if self.state == State.ACTING and not self.is_scanning and not self.tracking_enabled:
            elapsed = (now - self.state_enter_time).nanoseconds / 1e9
            if elapsed > 4.0:
                self.set_expression("idle")
                self.transition_to(State.IDLE)

        if self.is_scanning and self.state == State.ACTING:
            self._scan_tick(now)

    # ============================================================
    # 意图解析
    # ============================================================
    def _process_intent(self, text: str):
        for pattern, intent, forced_state in INTENT_PATTERNS:
            if re.search(pattern, text):
                self.get_logger().info(f"✅ 意图: {intent}")
                self.last_interaction = self.get_clock().now()
                if self.state == State.LISTENING:
                    self.transition_to(State.THINKING)
                self._execute_intent(intent, forced_state, text)
                return

        self.get_logger().info(f"❓ 未理解: [{text}]")
        self.set_expression("confused")
        self._delayed_transition(State.IDLE, 2.0)
        self.last_interaction = self.get_clock().now()

    def _execute_intent(self, intent: str, forced_state, text: str):
        if forced_state:
            if forced_state == State.IDLE and self.state == State.SLEEP:
                self._wake_up_animation()
            self.transition_to(forced_state)
            return

        # 追踪
        if intent == "track_start":
            self._custom_expression = None
            self._enable_tracking()
            self.set_expression("happy")
            self.transition_to(State.ACTING)
        elif intent == "track_stop":
            self._disable_tracking()
            self.set_expression("idle")
            self.transition_to(State.IDLE)

        # 看这边 → 小幅度摆动（不依赖DOA）
        elif intent == "look_at_me":
            self._custom_expression = None
            self._disable_tracking(callback=self._sway_greeting)
            self.transition_to(State.ACTING)

        # 方向
        elif intent == "turn_left":
            self._disable_tracking(callback=lambda: self._rotate_joint1_relative(0.4))
            self.transition_to(State.ACTING)
        elif intent == "turn_right":
            self._disable_tracking(callback=lambda: self._rotate_joint1_relative(-0.4))
            self.transition_to(State.ACTING)
        elif intent == "turn_center":
            self._disable_tracking(callback=lambda: self._publish_joint1(0.0))
            self.transition_to(State.ACTING)

        # 表情
        elif intent.startswith("expr_"):
            self.set_expression(intent[5:], custom=True)
            self.transition_to(State.IDLE)

        # 扫描
        elif intent == "scan":
            self._disable_tracking(callback=self._start_scan)
            self.transition_to(State.ACTING)

        # 问候 → 摆头+开心
        elif intent == "greet":
            self.set_expression("happy")
            self._sway_greeting()
            self.transition_to(State.ACTING)

        # 你是谁
        elif intent == "whoami":
            self.set_expression("listening")
            self.transition_to(State.IDLE)

    # ============================================================
    # 动作
    # ============================================================
    def set_expression(self, name: str, custom: bool = False):
        self.pub_expr.publish(String(data=name))
        if custom:
            self._custom_expression = name
        self.get_logger().info(f"😊 表情: {name}")

    def _enable_tracking(self):
        self.tracking_enabled = True
        self.pub_track.publish(Bool(data=True))
        self.pub_movetime.publish(Float32(data=30.0))
        self.get_logger().info("🔍 追踪已开启")

    def _disable_tracking(self, callback=None):
        if self.tracking_enabled:
            self.tracking_enabled = False
            self.pub_track.publish(Bool(data=False))
            self.get_logger().info("🛑 追踪已关闭")
            if callback:
                self._schedule_callback(0.5, callback)

    def _publish_joint1(self, angle: float, move_time_ms: float = 800.0):
        angle = max(-3.14, min(3.14, angle))
        self.pub_movetime.publish(Float32(data=move_time_ms))
        self.pub_joint1.publish(Float32(data=float(angle)))
        self.get_logger().info(f"🔧 joint1 → {angle:.2f}")

    def _rotate_joint1_relative(self, delta: float, move_time_ms: float = 800.0):
        self._publish_joint1(self.current_joints[0] + delta, move_time_ms)

    def _sway_greeting(self):
        """摆头打招呼：左右轻柔摆动"""
        base = self.current_joints[0]
        self._publish_joint1(base + 0.30, 500.0)
        self._schedule_callback(0.7, lambda: self._publish_joint1(base - 0.25, 500.0))
        self._schedule_callback(1.5, lambda: self._publish_joint1(base, 600.0))
        self._schedule_callback(2.3, lambda: self.set_expression("idle"))

    def _start_scan(self):
        self.is_scanning = True
        self.scan_start_time = self.get_clock().now()
        self.pub_movetime.publish(Float32(data=300.0))
        self.get_logger().info("🔭 开始扫描")

    def _stop_scan(self):
        self.is_scanning = False
        self._publish_joint1(0.0, 1000.0)
        self.transition_to(State.IDLE)

    def _scan_tick(self, now):
        elapsed = (now - self.scan_start_time).nanoseconds / 1e9
        # 自动巡视用更快周期
        cycle_duration = 2.0
        phase = (elapsed % cycle_duration) / cycle_duration
        angle = self.scan_range * math.sin(phase * 2 * math.pi)
        self._publish_joint1(angle, 150.0)
        # 自动巡视2.5秒，手动扫描10秒
        if elapsed > 10.0 and self.state == State.ACTING:
            self._stop_scan()

    def _wake_up_animation(self):
        """醒来动画（仅joint1+表情，不改高度）"""
        self.set_expression("loading")
        self._schedule_callback(0.4, lambda: self.set_expression("surprised"))
        self._schedule_callback(0.8, lambda: self._rotate_joint1_relative(0.15, 500.0))
        self._schedule_callback(1.5, lambda: self._rotate_joint1_relative(-0.25, 500.0))
        self._schedule_callback(2.3, lambda: (self._publish_joint1(0.0, 800.0), self.set_expression("idle")))

    # ============================================================
    # 空闲行为
    # ============================================================
    def idle_behavior(self):
        """空闲时更活跃——模拟活物东张西望（追踪开启时也跑，npu_tracker会覆盖）"""
        if self.state != State.IDLE:
            return
        if self.is_scanning:
            return

        r = random.random()
        if r < 0.20:
            # 小晃头
            delta = random.uniform(-0.12, 0.12)
            self._rotate_joint1_relative(delta, 400.0)
        elif r < 0.40:
            # 左右张望（快速来回扫一小段）
            self._quick_glance()
        elif r < 0.55:
            # 大范围慢速扫视（像在找什么）
            delta = random.uniform(-0.6, 0.6)
            self._rotate_joint1_relative(delta, 1500.0)
        elif r < 0.65:
            # 微微动（蠕动感）
            delta = random.uniform(-0.04, 0.04)
            self._rotate_joint1_relative(delta, 600.0)
        # 35%概率不动

    def _quick_glance(self):
        """快速左右看一眼"""
        base = self.current_joints[0]
        offset = random.choice([-0.25, 0.25])
        self._publish_joint1(base + offset, 300.0)
        self._schedule_callback(0.5, lambda: self._publish_joint1(base, 400.0))

    def _auto_patrol(self):
        """自动巡视一圈（2秒小范围扫描）"""
        self.get_logger().info("👀 自动巡视...")
        self.is_scanning = True
        self.scan_start_time = self.get_clock().now()
        self.pub_movetime.publish(Float32(data=400.0))
        # 2.5秒后自动停止
        self._schedule_callback(2.5, self._stop_auto_patrol)

    def _stop_auto_patrol(self):
        self.is_scanning = False
        self._publish_joint1(0.0, 1000.0)
        self._patrol_countdown = random.uniform(30.0, 90.0)  # 随机30-90秒后再巡

    # ============================================================
    # 辅助
    # ============================================================
    def _delayed_transition(self, state: str, delay: float):
        self._schedule_callback(delay, lambda: self.transition_to(state))

    def _schedule_callback(self, delay: float, callback):
        timer = self.create_timer(delay, lambda: (callback(), timer.cancel()))

    def sync_init_state(self):
        subs = self.pub_expr.get_subscription_count() + self.pub_track.get_subscription_count()
        if subs > 0:
            self.set_expression("idle")
            self._enable_tracking()  # 🆕 初始即开追踪
            self.get_logger().info("📡 初始状态已同步（追踪已开启）")
            self.init_timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = BrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
