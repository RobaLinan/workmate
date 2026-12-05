import collections
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PointStamped


class SimpleControlNode(Node):
    """行为/表情控制节点（决策层，gaze 只负责执行）

    - /wake_word_detected → 跟踪 True（wake_timeout_s 超时）
    - 人脸自动唤醒：人脸出现即跟踪；人在画面里持续刷新，人脸离开
      wake_timeout_s 后回睡；人脸消失超过 person_gap_s 再出现才算"新出现"
      （防止刚说去睡觉就被人脸立刻叫醒）
    - 找猫模式默认开启（cat_mode_default），本节点对 /robot/cat_mode 做
      回声+5s 心跳，gaze 重启后也能恢复模式
    - 找猫循环：无猫无人时找 sleep_gap_s → 睡 sleep_duration_s → 再找…
      看到猫即醒并重置计时
    - 表情由本节点管理：跟踪→listening、睡眠→sleep、找猫→seek（5s 心跳）
    - 下发 /robot/sleep (Bool) 给 gaze：True=回睡姿保持
    """

    def __init__(self):
        super().__init__("simple_control_node")
        self.declare_parameter("wake_timeout_s", 60.0)
        self.declare_parameter("sleep_gap_s", 300.0)
        self.declare_parameter("sleep_duration_s", 1500.0)
        self.declare_parameter("auto_wake_person", True)  # 人脸出现自动唤醒
        self.declare_parameter("person_gap_s", 30.0)      # 人脸消失多久后再出现才允许自动唤醒
        self.declare_parameter("cat_mode_default", True)  # 启动即开找猫模式
        self.declare_parameter("cat_confirm_hits", 3)     # 窗口内至少命中几次才算真看到猫（滤单帧误检）
        self.declare_parameter("cat_confirm_window_s", 1.5)
        self.wake_timeout_s = float(self.get_parameter("wake_timeout_s").value)
        self.sleep_gap_s = float(self.get_parameter("sleep_gap_s").value)
        self.sleep_duration_s = float(self.get_parameter("sleep_duration_s").value)
        self.auto_wake_person = bool(self.get_parameter("auto_wake_person").value)
        self.person_gap_s = float(self.get_parameter("person_gap_s").value)
        self.cat_confirm_hits = int(self.get_parameter("cat_confirm_hits").value)
        self.cat_confirm_window_s = float(self.get_parameter("cat_confirm_window_s").value)

        self.pub_track = self.create_publisher(Bool, "/robot/is_tracking_person", 10)
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.pub_sleep = self.create_publisher(Bool, "/robot/sleep", 10)
        self.pub_cat_mode = self.create_publisher(Bool, "/robot/cat_mode", 10)

        self.sub_wake = self.create_subscription(
            Bool, "/wake_word_detected", self.wake_word_callback, 10)
        # 回声订阅：voice_router 也会直接发跟踪指令（look_at_person/go_sleep）
        self.sub_track = self.create_subscription(
            Bool, "/robot/is_tracking_person", self.track_callback, 10)
        self.sub_cat_mode = self.create_subscription(
            Bool, "/robot/cat_mode", self.cat_mode_callback, 10)
        self.sub_cat = self.create_subscription(
            PointStamped, "/cat_detection_2d", self.cat_detection_callback, 10)
        self.sub_person = self.create_subscription(
            PointStamped, "/person_detection_2d", self.person_detection_callback, 10)

        self.tracking = False
        self.track_until = 0.0
        self.cat_mode = bool(self.get_parameter("cat_mode_default").value)
        self.last_cat = time.monotonic()
        self.sleep_until = 0.0
        self.person_seen_t = -1e9
        self.cat_hits = collections.deque()

        self._sleep_cmd = None
        self._expr = None
        self._cat_cmd = None
        self._last_sleep_pub = 0.0
        self._last_expr_pub = 0.0
        self._last_cat_pub = 0.0
        self.timer = self.create_timer(0.5, self._tick)
        self.get_logger().info("SimpleControl 已启动（表情/睡眠决策层）")

    def wake_word_callback(self, msg):
        if msg.data:
            self.get_logger().info(">>> 检测到唤醒词！")
            self.tracking = True
            self.track_until = time.monotonic() + self.wake_timeout_s
            m = Bool()
            m.data = True
            self.pub_track.publish(m)

    def track_callback(self, msg):
        # 收到任何来源的跟踪状态（含本节点回声 / voice_router 指令）
        self.tracking = bool(msg.data)
        if self.tracking:
            self.track_until = time.monotonic() + self.wake_timeout_s

    def person_detection_callback(self, msg):
        if not self.auto_wake_person:
            return
        now = time.monotonic()
        gap = now - self.person_seen_t
        self.person_seen_t = now
        if self.tracking:
            # 人在画面里：持续续期，人走了才会超时回睡
            self.track_until = now + self.wake_timeout_s
            return
        # 人脸消失不足 person_gap_s 就再次出现：视为"人还在"（如刚说了去睡觉），
        # 不自动唤醒；等真正离开后再回来才叫醒
        if gap < self.person_gap_s:
            return
        self.get_logger().info(">>> 检测到人脸，自动唤醒")
        self.tracking = True
        self.track_until = now + self.wake_timeout_s
        m = Bool()
        m.data = True
        self.pub_track.publish(m)

    def cat_mode_callback(self, msg):
        enabled = bool(msg.data)
        if enabled and not self.cat_mode:
            # 开启找猫：重置计时，给一个 sleep_gap 的宽限
            self.last_cat = time.monotonic()
            self.sleep_until = 0.0
        if enabled != self.cat_mode:
            self.get_logger().info(f"找猫模式 {'开启' if enabled else '关闭'}")
        self.cat_mode = enabled

    def cat_detection_callback(self, msg):
        now = time.monotonic()
        self.cat_hits.append(now)
        while self.cat_hits and now - self.cat_hits[0] > self.cat_confirm_window_s:
            self.cat_hits.popleft()
        if len(self.cat_hits) < self.cat_confirm_hits:
            return  # 单帧闪现（YOLO 误检白墙/天花板）不算看到猫
        self.last_cat = now
        self.sleep_until = 0.0  # 看到猫即醒

    def _tick(self):
        # 参数实时读取，支持 ros2 param set 在线调试
        self.wake_timeout_s = float(self.get_parameter("wake_timeout_s").value)
        self.sleep_gap_s = float(self.get_parameter("sleep_gap_s").value)
        self.sleep_duration_s = float(self.get_parameter("sleep_duration_s").value)
        self.auto_wake_person = bool(self.get_parameter("auto_wake_person").value)
        self.person_gap_s = float(self.get_parameter("person_gap_s").value)
        self.cat_confirm_hits = int(self.get_parameter("cat_confirm_hits").value)
        self.cat_confirm_window_s = float(self.get_parameter("cat_confirm_window_s").value)
        now = time.monotonic()

        if self.tracking and now >= self.track_until:
            self.get_logger().info(">>> 跟踪超时")
            self.tracking = False
            if self.cat_mode:
                self.last_cat = now  # 人走后给一轮找猫宽限
            m = Bool()
            m.data = False
            self.pub_track.publish(m)

        # --- 睡眠决策 ---
        if self.tracking:
            self.sleep_until = 0.0
            sleep = False
        elif self.cat_mode:
            if now < self.sleep_until:
                sleep = True
            elif self.sleep_until > 0.0:
                # 睡满一轮：醒来开始新一轮找猫
                self.get_logger().info(">>> 睡醒，继续找猫")
                self.sleep_until = 0.0
                self.last_cat = now
                sleep = False
            elif now - self.last_cat > self.sleep_gap_s:
                self.sleep_until = now + self.sleep_duration_s
                self.get_logger().info(
                    f">>> 已 {self.sleep_gap_s:.0f}s 没有猫，休眠 {self.sleep_duration_s:.0f}s")
                sleep = True
            else:
                sleep = False
        else:
            sleep = True

        # --- 发布：变化即发 + 5s 心跳（覆盖 DDS 发现期与外部节点重启）---
        if self.cat_mode != self._cat_cmd or now - self._last_cat_pub > 5.0:
            m = Bool()
            m.data = self.cat_mode
            self.pub_cat_mode.publish(m)
            self._cat_cmd = self.cat_mode
            self._last_cat_pub = now
        if sleep != self._sleep_cmd or now - self._last_sleep_pub > 5.0:
            m = Bool()
            m.data = sleep
            self.pub_sleep.publish(m)
            self._sleep_cmd = sleep
            self._last_sleep_pub = now

        expr = "listening" if self.tracking else ("sleep" if sleep else "seek")
        if expr != self._expr or now - self._last_expr_pub > 5.0:
            m = String()
            m.data = expr
            self.pub_expr.publish(m)
            self._expr = expr
            self._last_expr_pub = now


def main(args=None):
    rclpy.init(args=args)
    node = SimpleControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
