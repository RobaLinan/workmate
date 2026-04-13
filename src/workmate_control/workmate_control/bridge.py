import rclpy
from rclpy.node import Node
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data

class MicroRosBridge(Node):
    def __init__(self):
        super().__init__('moveit_to_microros_bridge')

        # 1. 订阅 ros2_control 的状态
        self.sub = self.create_subscription(
            JointTrajectoryControllerState,
            '/arm_controller/controller_state',
            self.state_cb,
            10)

        # 2. 发布给 ESP32 的指令
        self.pub = self.create_publisher(
            JointState,
            '/joint_commands',
            10)

        # 3. 监听 ESP32 的反馈
        self.state_sub = self.create_subscription(
            JointState, '/esp_joint_states', self.esp_state_cb, qos_profile_sensor_data)

        # 4. 发布给 MoveIt 的状态
        self.state_pub = self.create_publisher(
            JointState, '/joint_states', 10)

        self.get_logger().info("Micro-ROS 桥梁已上线！已开启 joint2 单轴物理反转外挂！")

    def state_cb(self, msg):
        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = msg.joint_names
        
        desired_positions = list(msg.desired.positions)

        try:
            idx = msg.joint_names.index('joint3')
            desired_positions[idx] = -desired_positions[idx]
        except ValueError:
            pass # 万一这包数据里没包含 joint2，就不管它
        try:
            idx = msg.joint_names.index('joint4')
            desired_positions[idx] = -desired_positions[idx]
        except ValueError:
            pass # 万一这包数据里没包含 joint2，就不管它

        cmd_msg.position = desired_positions 
        self.pub.publish(cmd_msg)

    def esp_state_cb(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        current_positions = list(msg.position)

        try:
            idx = msg.name.index('joint3')
            current_positions[idx] = -current_positions[idx]
        except ValueError:
            pass
        try:
            idx = msg.name.index('joint4')
            current_positions[idx] = -current_positions[idx]
        except ValueError:
            pass

        msg.position = current_positions
        self.state_pub.publish(msg)

def main():
    rclpy.init()
    node = MicroRosBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
