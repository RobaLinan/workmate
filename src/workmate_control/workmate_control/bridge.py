#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from rclpy.qos import qos_profile_sensor_data

class MicroRosBridge(Node):
    def __init__(self):
        super().__init__('moveit_to_microros_bridge')

        self.sub = self.create_subscription(
            JointTrajectoryControllerState,
            '/arm_controller/controller_state',
            self.state_cb, 10)
        self.pub = self.create_publisher(JointState, '/joint_commands', 10)
        self.state_sub = self.create_subscription(
            JointState, '/esp_joint_states', self.esp_state_cb, qos_profile_sensor_data)
        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)

        # 单独订阅4个轴位置，在bridge里转发
        self.cmd_buffer = [0.0, 1.5, -1.2, 0.5] # 初始台地
        self.move_time = 3000.0
        self.joint1_sub = self.create_subscription(Float32, '/cmd/joint1', self.joint1_cb, 10)
        self.joint2_sub = self.create_subscription(Float32, '/cmd/joint2', self.joint2_cb, 10)
        self.joint3_sub = self.create_subscription(Float32, '/cmd/joint3', self.joint3_cb, 10)
        self.joint4_sub = self.create_subscription(Float32, '/cmd/joint4', self.joint4_cb, 10)

        # 状态记忆变量
        self.real_hardware_positions = None
        self.last_sent_positions = None

        self.get_logger().info("Micro-ROS 桥梁已上线！")

    def joint1_cb(self, msg):
        self.cmd_buffer[0] = msg.data
        self.send_to_hardware(self.move_time)

    def joint2_cb(self, msg):
        self.cmd_buffer[1] = msg.data
        self.send_to_hardware(1000.0)

    def joint3_cb(self, msg):
        self.cmd_buffer[2] = msg.data
        self.send_to_hardware(1000.0)

    def joint4_cb(self, msg):
        self.cmd_buffer[3] = msg.data
        self.send_to_hardware(1000.0)

    def send_to_hardware(self, time):
        # 统一打包成 JointState 发给 ESP32
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        positions = list(self.cmd_buffer)
        positions[2] = -positions[2]
        positions[3] = -positions[3]
        msg.position = positions
        msg.velocity = [time, 0.0, 0.0, 0.0]
        self.pub.publish(msg)

    def state_cb(self, msg):
        # 👑 终极防御 1：如果 MoveIt 发来空数据，直接丢弃，防止崩溃
        if not msg.joint_names or not msg.desired.positions:
            return 

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = msg.joint_names
        
        desired_positions = list(msg.desired.positions)

        # 👑 终极防御 2：确保记忆数组不为空，且长度必须和 MoveIt 发来的长度一致
        if self.last_sent_positions is None or len(self.last_sent_positions) != len(desired_positions):
            if self.real_hardware_positions is not None and len(self.real_hardware_positions) == len(desired_positions):
                self.last_sent_positions = list(self.real_hardware_positions)
            else:
                self.last_sent_positions = list(desired_positions)

        # ==========================================
        # 👑 智能减震器：只拦“疯狗跳”，丝滑放行 MoveIt 轨迹
        # ==========================================
        for i in range(len(desired_positions)):
            diff = desired_positions[i] - self.last_sent_positions[i]
            
            # 拦截开机或异常的突变 (> 0.2 弧度)
            if abs(diff) > 0.2:
                if diff > 0:
                    self.last_sent_positions[i] += 0.01
                else:
                    self.last_sent_positions[i] -= 0.01
            else:
                # 正常的 MoveIt 轨迹，绝对不拦截，原汁原味透传！
                self.last_sent_positions[i] = desired_positions[i]

        final_cmds = list(self.last_sent_positions)

        # ==========================================
        # 极性反转 (维持原样)
        # ==========================================
        for target_joint in ['joint3', 'joint4']:
            try:
                idx = msg.joint_names.index(target_joint)
                final_cmds[idx] = -final_cmds[idx]
            except ValueError:
                pass

        cmd_msg.position = final_cmds
        self.pub.publish(cmd_msg)

    def esp_state_cb(self, msg):
        # 👑 终极防御 3：防止 ESP32 发送空数据导致崩溃
        if not msg.name or not msg.position:
            return

        msg.header.stamp = self.get_clock().now().to_msg()
        current_positions = list(msg.position)

        for target_joint in ['joint3', 'joint4']:
            try:
                idx = msg.name.index(target_joint)
                current_positions[idx] = -current_positions[idx]
            except ValueError:
                pass

        self.real_hardware_positions = list(current_positions)
        msg.position = current_positions
        self.state_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MicroRosBridge()
    node.send_to_hardware(3000.0) # 初始位置
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
