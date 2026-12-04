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

        # 初始指令缓存区（初始台地 = run_gaze 默认睡姿，保证启动位姿与睡眠一致）
        self.cmd_buffer = [0.0, 1.9980530738830566, -1.9980530738830566, 1.0053097009658813]
        self.move_time = 1000.0 # 默认移动时间 (毫秒)，数值越小速度越快
        self.manual_cmd_updated = False

        # ==========================================
        # 1. 速度/时间 独立话题 (供其他节点读写/控制)
        # ==========================================
        self.time_sub = self.create_subscription(Float32, '/cmd/move_time', self.move_time_cb, 10)
        # （可选）把当前的运行时间发布出去，让其他节点能读取确认
        self.time_pub = self.create_publisher(Float32, '/current_move_time', 10)

        # ==========================================
        # 2. 各个轴位置指令话题
        # ==========================================
        self.joint1_sub = self.create_subscription(Float32, '/cmd/joint1', self.joint1_cb, 10)
        self.joint2_sub = self.create_subscription(Float32, '/cmd/joint2', self.joint2_cb, 10)
        self.joint3_sub = self.create_subscription(Float32, '/cmd/joint3', self.joint3_cb, 10)
        self.joint4_sub = self.create_subscription(Float32, '/cmd/joint4', self.joint4_cb, 10)

        # 定时器，0.05秒(20Hz)检查一次是否需要统一发送
        self.timer = self.create_timer(0.05, self.timer_cb)

        # 状态记忆变量
        self.real_hardware_positions = None
        self.last_sent_positions = None

        self.get_logger().info("Micro-ROS 桥梁已上线！已启用独立的速度/时间控制话题。")

    # --- 独立的速度/时间回调 ---
    def move_time_cb(self, msg):
        # 限制一个最小值，防止其他节点发0或负数导致硬件崩溃
        if msg.data < 50.0:
            self.move_time = 50.0
            self.get_logger().warn("接收到的 move_time 太小，已强制限制为 50.0 ms")
        else:
            self.move_time = msg.data
        
        # 把更新后的当前速度广播出去，供其他节点读取
        current_time_msg = Float32()
        current_time_msg.data = self.move_time
        self.time_pub.publish(current_time_msg)

    # --- 各个轴位置回调 (只更新位置，不干涉速度) ---
    def joint1_cb(self, msg):
        self.cmd_buffer[0] = msg.data
        self.manual_cmd_updated = True

    def joint2_cb(self, msg):
        self.cmd_buffer[1] = msg.data
        self.manual_cmd_updated = True

    def joint3_cb(self, msg):
        self.cmd_buffer[2] = msg.data
        self.manual_cmd_updated = True

    def joint4_cb(self, msg):
        self.cmd_buffer[3] = msg.data
        self.manual_cmd_updated = True

    def timer_cb(self):
        # 只要有位置更新，就用当前的 self.move_time 一起打包发送
        if self.manual_cmd_updated:
            self.send_to_hardware(self.move_time)
            self.manual_cmd_updated = False

    def send_to_hardware(self, time):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        positions = list(self.cmd_buffer)
        positions[2] = -positions[2]
        positions[3] = -positions[3]
        msg.position = positions
        msg.velocity = [time, 0.0, 0.0, 0.0]
        self.pub.publish(msg)

    def state_cb(self, msg):
        if not msg.joint_names or not msg.desired.positions:
            return

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = msg.joint_names

        desired_positions = list(msg.desired.positions)

        if self.last_sent_positions is None or len(self.last_sent_positions) != len(desired_positions):
            if self.real_hardware_positions is not None and len(self.real_hardware_positions) == len(desired_positions):
                self.last_sent_positions = list(self.real_hardware_positions)
            else:
                self.last_sent_positions = list(desired_positions)

        for i in range(len(desired_positions)):
            diff = desired_positions[i] - self.last_sent_positions[i]

            if abs(diff) > 0.2:
                if diff > 0:
                    self.last_sent_positions[i] += 0.01
                else:
                    self.last_sent_positions[i] -= 0.01
            else:
                self.last_sent_positions[i] = desired_positions[i]

        final_cmds = list(self.last_sent_positions)

        for target_joint in ['joint3', 'joint4']:
            try:
                idx = msg.joint_names.index(target_joint)
                final_cmds[idx] = -final_cmds[idx]
            except ValueError:
                pass

        cmd_msg.position = final_cmds
        self.pub.publish(cmd_msg)

    def esp_state_cb(self, msg):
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
