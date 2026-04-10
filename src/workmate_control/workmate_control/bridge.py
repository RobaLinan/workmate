import rclpy
from rclpy.node import Node
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data

class MicroRosBridge(Node):
    def __init__(self):
        super().__init__('moveit_to_microros_bridge')
        
        # 1. 订阅 ros2_control 算出来的平滑插补轨迹（频率大概是 50Hz）
        self.sub = self.create_subscription(
            JointTrajectoryControllerState,
            '/arm_controller/controller_state',
            self.state_cb,
            10)
            
        # 2. 发布给 ESP32 的目标指令
        # ⚠️ 假设你的 /joint_commands 接收的是 JointState 类型。
        # 如果你用了 std_msgs/Float64MultiArray，请自行修改下面这行和回调函数
        self.pub = self.create_publisher(
            JointState, 
            '/joint_commands', 
            10)

        # 新增：窃听 ESP32 发出的无头绪时间状态
        self.state_sub = self.create_subscription(
            JointState, '/esp_joint_states', self.esp_state_cb, qos_profile_sensor_data)

        # 新增：伪装成合法的 joint_states 重新发布
        self.state_pub = self.create_publisher(
            JointState, '/joint_states', 10)
            
        self.get_logger().info("Micro-ROS 神经桥梁已上线！正在窃听控制器指令...")

    def state_cb(self, msg):
        # 提取 MoveIt 期望的当前瞬间关节角度 (Desired Positions)
        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = msg.joint_names
        cmd_msg.position = msg.desired.positions # 这里是 float64[]，单位是弧度(Radian)
        
        # 狂暴转发给 ESP32 的 micro-ROS 节点！
        self.pub.publish(cmd_msg)

    # 新增：篡改时间戳的回调函数
    def esp_state_cb(self, msg):
        # 强行打上 PC 现在的 Unix 时间戳！
        msg.header.stamp = self.get_clock().now().to_msg()
        # 原封不动地把位置数据发出去
        self.state_pub.publish(msg)

def main():
    rclpy.init()
    node = MicroRosBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
