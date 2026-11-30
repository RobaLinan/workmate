import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

class SimpleControlNode(Node):
    def __init__(self):
        super().__init__('simple_control_node')
        self.is_tracking_pub = self.create_publisher(Bool, '/robot/is_tracking_person', 10)
        self.expression_pub = self.create_publisher(String, '/robot/expression', 10)
        self.subscription = self.create_subscription(Bool, '/wake_word_detected', self.wake_word_callback, 10)

        self.timeout_duration = 60.0
        self.main_timer = None

        # 修改点：将定时器改为 0.5 秒循环一次，直到确认发送成功后再取消
        self.init_timer = self.create_timer(0.5, self.on_init_timer_tick)
        self.init_attempts = 0

    def on_init_timer_tick(self):
        # 检查是否有其他节点订阅了这两个话题
        track_subs = self.is_tracking_pub.get_subscription_count()
        expr_subs = self.expression_pub.get_subscription_count()

        # 只要有任何一个订阅者连上了，就发送初始状态
        if track_subs > 0 or expr_subs > 0:
            self.publish_state(is_tracking=False, expression='sleep')
            self.get_logger().info('>>> 已检测到订阅者，完成初始状态(sleep)同步。')
            self.init_timer.cancel() # 发送成功后取消定时器
        else:
            self.init_attempts += 1
            if self.init_attempts % 4 == 0: # 每 2 秒打印一次提示，防止刷屏
                self.get_logger().info('等待目标节点订阅，尚未发送初始状态...')

    def wake_word_callback(self, msg):
        if msg.data is True:
            self.get_logger().info('>>> 检测到唤醒词！')
            self.publish_state(is_tracking=True, expression='listening')
            if self.main_timer is not None:
                self.main_timer.cancel()
            self.main_timer = self.create_timer(self.timeout_duration, self.timeout_callback)

    def timeout_callback(self):
        self.get_logger().info('>>> 1分钟超时...')
        self.publish_state(is_tracking=False, expression='sleep')
        if self.main_timer is not None:
            self.main_timer.cancel()
            self.main_timer = None

    def publish_state(self, is_tracking, expression):
        track_msg = Bool()
        track_msg.data = is_tracking
        self.is_tracking_pub.publish(track_msg)

        expr_msg = String()
        expr_msg.data = expression
        self.expression_pub.publish(expr_msg)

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

if __name__ == '__main__':
    main()
