import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PointStamped


class SimpleControlNode(Node):
    """行为/表情控制节点（决策层，gaze 只负责执行）

    - /wake_word_detected → 跟踪 True（wake_timeout_s 超时）
    - 表情由本节点管理：跟踪→listening、睡眠→sleep、找猫→seek（5s 心跳）
    - 睡眠决策：找猫开启时 sleep_gap_s 无猫 → 睡 sleep_duration_s；
      找猫关闭且未跟踪 → 直接待机睡姿
    - 下发 /robot/sleep (Bool) 给 gaze：True=回睡姿保持
    """

    def __init__(self):
        super().__init__("simple_control_node")
        self.declare_parameter("wake_timeout_s", 60.0)
        self.declare_parameter("sleep_gap_s", 300.0)
        self.declare_parameter("sleep_duration_s", 1500.0)
        self.wake_timeout_s = float(self.get_parameter("wake_timeout_s").value)
        self.sleep_gap_s = float(self.get_parameter("sleep_gap_s").value)
        self.sleep_duration_s = float(self.get_parameter("sleep_duration_s").value)

        self.pub_track = self.create_publisher(Bool, "/robot/is_tracking_person", 10)
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.pub_sleep = self.create_publisher(Bool, "/robot/sleep", 10)

        self.sub_wake = self.create_subscription(
            Bool, "/wake_word_detected", self.wake_word_callback, 10)
        # 回声订阅：voice_router 也会直接发跟踪指令（look_at_person/go_sleep）
        self.sub_track = self.create_subscription(
            Bool, "/robot/is_tracking_person", self.track_callback, 10)
        self.sub_cat_mode = self.create_subscription(
            Bool, "/robot/cat_mode", self.cat_mode_callback, 10)
        self.sub_cat = self.create_subscription(
            PointStamped, "/cat_detection_2d", self.cat_detection_callback, 10)

        self.tracking = False
        self.track_until = 0.0
        self.cat_mode = False
        self.last_cat = time.monotonic()
        self.sleep_until = 0.0

        self._sleep_cmd = None
        self._expr = None
        self._last_sleep_pub = 0.0
        self._last_expr_pub = 0.0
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

    def cat_mode_callback(self, msg):
        enabled = bool(msg.data)
        if enabled and not self.cat_mode:
            # 开启找猫：重置计时，给一个 sleep_gap 的宽限
            self.last_cat = time.monotonic()
            self.sleep_until = 0.0
        self.cat_mode = enabled
        self.get_logger().info(f"找猫模式 {'开启' if enabled else '关闭'}")

    def cat_detection_callback(self, msg):
        self.last_cat = time.monotonic()
        self.sleep_until = 0.0  # 看到猫即醒

    def _tick(self):
        # 参数实时读取，支持 ros2 param set 在线调试
        self.wake_timeout_s = float(self.get_parameter("wake_timeout_s").value)
        self.sleep_gap_s = float(self.get_parameter("sleep_gap_s").value)
        self.sleep_duration_s = float(self.get_parameter("sleep_duration_s").value)
        now = time.monotonic()

        if self.tracking and now >= self.track_until:
            self.get_logger().info(">>> 跟踪超时")
            self.tracking = False
            m = Bool()
            m.data = False
            self.pub_track.publish(m)

        # --- 睡眠决策 ---
        if self.tracking:
            self.sleep_until = 0.0
            sleep = False
        elif self.cat_mode:
            if now - self.last_cat > self.sleep_gap_s and now >= self.sleep_until:
                self.sleep_until = now + self.sleep_duration_s
                self.last_cat = now  # 醒来后再给一个宽限
                self.get_logger().info(
                    f">>> 已 {self.sleep_gap_s:.0f}s 没有猫，休眠 {self.sleep_duration_s:.0f}s")
            sleep = now < self.sleep_until
        else:
            sleep = True

        # --- 发布：变化即发 + 5s 心跳（覆盖 DDS 发现期与外部节点重启）---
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
