import rclpy
import math
import time
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from std_msgs.msg import Bool
from controller_manager_msgs.srv import SwitchController

class DirectTracker(Node):

    def __init__(self):
        super().__init__('direct_tracker_node')
        
        # 发布轴1位置
        self.pub = self.create_publisher(Float32, '/cmd/joint1', 10)

        # 订阅轴位置
        self.state_sub = self.create_subscription(JointState, '/joint_states', self.on_joint_received, 10)

        # 订阅doa
        self.doa_sub = self.create_subscription(Float32, '/mic/doa_angle', self.on_doa_received, 10)
        self.speak_sub = self.create_subscription(Bool, '/mic/is_speaking', self.on_speaking_triggered, 10)
        
        # 当前 4 个轴的默认角度 (弧度)
        self.current_angle = 0.0 
        self.real_angles = [0.0, 0.0, 0.0, 0.0] 

        self.get_logger().info("🎯 直达硬件追踪模式已启动！")
        self.speaking = False
        # self.deactivate_all()

        self.last_move_time = self.get_clock().now()
        self.last_doa_data = 0.0
        
    def on_joint_received(self, msg):
        try:
            # 无论顺序怎么变，我们只精准提取我们要的数据
            idx1 = msg.name.index('joint1')
            idx2 = msg.name.index('joint2')
            idx3 = msg.name.index('joint3')
            idx4 = msg.name.index('joint4')

            self.real_angles[0] = msg.position[idx1]
            self.real_angles[1] = msg.position[idx2]
            self.real_angles[2] = msg.position[idx3]
            self.real_angles[3] = msg.position[idx4]
        except ValueError:
            # 如果还没收到完整的关节名，就先跳过
            pass

    def look_at_target(self, target_yaw):
        """
        target_yaw: 一轴(底座)的弧度，控制左右朝向 DOA
        move_time_ms: 你想让它花多少毫秒平滑转过去
        """
        if all(v == 0.0 for v in self.real_angles):
            self.get_logger().warn("尚未收到硬件反馈，暂不发送指令")
            return
        
        msg = Float32()
        msg.data = target_yaw
        self.pub.publish(msg)
        self.get_logger().info(f"发送追踪指令: Yaw={target_yaw:.2f}")
        self.last_move_time = self.get_clock().now()

    def on_speaking_triggered(self, msg):
        self.speaking = msg.data

    # 收到麦克风或摄像头数据的回调
    def on_doa_received(self, msg):
        now = self.get_clock().now()
        if (now - self.last_move_time).nanoseconds < 8e9: # 如果距离上次移动不到 8 秒
            return # 别动，跳过这次回调
        if not self.speaking:
            return
        raw_degree = msg.data
        if raw_degree == 0.0:
            return
        if raw_degree < 60.0:
            return
        if raw_degree > 300.0:
            return
        if raw_degree == self.last_doa_data:
            return

        self.last_doa_data = raw_degree
        standard_degree = raw_degree - 180.0
        angle_in_radians = math.radians(standard_degree)

        angle_difference = -angle_in_radians
        if abs(angle_difference) < 0.01:
            return

        new_yaw = self.real_angles[0] + angle_difference
        new_yaw = math.atan2(math.sin(new_yaw), math.cos(new_yaw))
        self.get_logger().info(f"声音方向:{raw_degree}，偏移后{standard_degree} {angle_difference} 弧度")
        self.look_at_target(target_yaw=new_yaw)
        
def main(args=None):
    rclpy.init(args=args)
    node = DirectTracker()
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
