import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import math

class ArmControllerNode(Node):
    def __init__(self):
        super().__init__('arm_controller_node')

        # 1. 定义物理参数 (单位: 米)
        self.L1 = 0.169  # 大臂长度
        self.L2 = 0.127  # 小臂长度
        self.ideal_x = 0.15 # 假设我们保持一个固定的水平距离
        self.min_x = 0.08
        self.horizontal_offset = 0.3  # 静态安装偏差校准
        self.R_max = self.L1 + self.L2 - 0.002

        # 2. 创建订阅者：订阅高度值
        self.subscription = self.create_subscription(
            Float32,
            'target_altitude',
            self.altitude_callback,
            10)

        # 3. 创建发布者：发布关节位置
        self.p2_pub = self.create_publisher(Float32, '/cmd/joint2', 10)
        self.p3_pub = self.create_publisher(Float32, '/cmd/joint3', 10)
        self.p4_pub = self.create_publisher(Float32, '/cmd/joint4', 10)

        self.get_logger().info('Arm Controller Node has started.')

    def altitude_callback(self, msg):
        target_input = msg.data
        y = -0.1 - target_input  # 目标高度
        x = self.ideal_x # 目标水平位

        # 检查理想坐标是否超出了物理臂展极限
        if (self.ideal_x**2 + y**2) > self.R_max**2:
            # 如果够不到，优先保证 y 高度，计算当前高度下能伸出的最大 x
            # x^2 + y^2 = R_max^2  =>  x = sqrt(R_max^2 - y^2)
            # 需要先检查 y 是否本身就已经超过了绝对臂展极限
            if abs(y) > self.R_max:
                self.get_logger().warn('Target altitude absolutely out of reach!')
                return
            
            dynamic_x = math.sqrt(self.R_max**2 - y**2)
        else:
            # 如果在臂展范围内，就用理想距离
            dynamic_x = self.ideal_x
            
        # 安全死区限制：无论如何不能小于最小安全距离
        if dynamic_x < self.min_x:
            self.get_logger().warn('Safety triggered: X too close to base. Clamping.')
            dynamic_x = self.min_x
            # 注意：一旦 x 被强制限制为 min_safe_x，此时如果 y 还在极限位置，
            # 下面的 IK 计算依然会失败，所以我们需要重新计算对应的 y
            max_y_for_min_x = math.sqrt(self.R_max**2 - self.min_x**2)
            y = max_y_for_min_x if y > 0 else -max_y_for_min_x

        x = dynamic_x

        try:
            # --- 核心逻辑：逆运动学计算 (2-DOF Planar IK) ---
            # 计算关节 3 (Elbow)
            # cos(theta3) = (x^2 + y^2 - L1^2 - L2^2) / (2 * L1 * L2)
            cos_theta3 = (x**2 + y**2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
            
            # 检查是否超出物理范围
            if not (-1.0 <= cos_theta3 <= 1.0):
                self.get_logger().warn('Target altitude out of reach!')
                return

            theta3 = math.acos(cos_theta3) # 这里取正值（上弯型）

            # 计算关节 2 (Shoulder)
            theta2 = math.atan2(y, x) - math.atan2(self.L2 * math.sin(theta3), self.L1 + self.L2 * math.cos(theta3))

            # 计算偏移
            send_j2 = -float(theta2)
            send_j3 = -float(theta3)
            send_j4 = send_j2 - send_j3 - (math.pi / 2) - self.horizontal_offset 
            # 4. 发布结果
            self.publish_joints(send_j2, send_j3, send_j4)
            
            # 延时，把当前高度也发布出去
        except Exception as e:
            self.get_logger().error(f'Calculation error: {e}')

    def publish_joints(self, j2, j3, j4):
        msg2, msg3, msg4 = Float32(), Float32(), Float32()
        msg2.data = float(j2)
        msg3.data = float(j3)
        msg4.data = float(j4)
        
        self.p2_pub.publish(msg2)
        self.p3_pub.publish(msg3)
        self.p4_pub.publish(msg4)
        
        self.get_logger().info(f'Published -> J2: {j2:.2f}, J3: {j3:.2f}, J4: {j4:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = ArmControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
