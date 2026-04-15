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
        
        # ros2_control
        self.cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('服务未就绪，继续等待中...')

        # 直接连接 ESP32 的指令入口
        self.pub = self.create_publisher(JointState, '/joint_commands', 10)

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
        self.deactivate_all()

        self.last_move_time = self.get_clock().now()
        
    def deactivate_all(self):
        # 1. 创建一个请求对象
        request = SwitchController.Request()

        # 2. 填充表单内容
        request.activate_controllers = []                 # 要开启的控制器名字
        request.deactivate_controllers = ['arm_controller', 'joint_state_broadcaster']               # 要关闭的
        request.strictness = 2                            # 2 代表 STRICT（严格执行）
        request.start_asap = True                         # 尽快启动

        self.future = self.cli.call_async(request)
        self.future.add_done_callback(self.on_activate_response)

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

    def on_activate_response(self, future):
        try:
            response = future.result()
            if response.ok:
                self.get_logger().info("✅ 控制器激活成功！")
            else:
                self.get_logger().warn("❌ 控制器激活失败。")
        except Exception as e:
            self.get_logger().error(f"服务调用出错: {e}")

    def look_at_target(self, target_yaw, move_time_ms):
        """
        target_yaw: 一轴(底座)的弧度，控制左右朝向 DOA
        move_time_ms: 你想让它花多少毫秒平滑转过去
        """
        if all(v == 0.0 for v in self.real_angles):
            self.get_logger().warn("尚未收到硬件反馈，暂不发送指令")
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4']
        
        # 更新我们要去的目标角度
        self.current_angle = target_yaw
        msg.position = [self.current_angle, self.real_angles[1], self.real_angles[2], self.real_angles[3]]
        
        # 👑 偷梁换柱：把时间(毫秒)塞进 velocity 数组的第一个元素里传给 ESP32！
        msg.velocity = [float(move_time_ms), 0.0, 0.0, 0.0]
        
        self.pub.publish(msg)
        self.get_logger().info(f"发送追踪指令: Yaw={target_yaw:.2f},  耗时={move_time_ms}ms")
        self.last_move_time = self.get_clock().now()

    def on_speaking_triggered(self, msg):
        self.speaking = msg.data

    # 收到麦克风或摄像头数据的回调
    def on_doa_received(self, msg):
        now = self.get_clock().now()
        if (now - self.last_move_time).nanoseconds < 5e9: # 如果距离上次移动不到 5 秒
            return # 别动，跳过这次回调
        if not self.speaking:
            return
        raw_degree = msg.data
        if raw_degree == 0.0:
            return

        standard_degree = raw_degree - 180.0
        angle_in_radians = math.radians(standard_degree)

        angle_difference = -angle_in_radians
        if abs(angle_difference) < 0.01:
            return

        new_yaw = self.real_angles[0] + angle_difference
        new_yaw = math.atan2(math.sin(new_yaw), math.cos(new_yaw))
        self.get_logger().info(f"声音方向: {angle_difference} 弧度")
        self.look_at_target(target_yaw=new_yaw, move_time_ms=1000)
        
def main(args=None):
    rclpy.init(args=args)
    node = DirectTracker()
    
    node.look_at_target(0.0, 2000)
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
