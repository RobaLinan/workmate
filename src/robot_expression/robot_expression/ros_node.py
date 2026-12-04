#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情节点

订阅 topic: /robot/expression (std_msgs/String)
接收表情名称字符串，实时切换表情

表情名称:
    idle, happy, sad, surprised, angry, confused, sleep, loading, listening, seek, speaking
"""

import pygame
import sys
import threading
import signal

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# 导入表情模块
from .expressions import ExpressionManager, SCREEN_SIZE, FPS, BG_COLOR


class RobotExpressionNode(Node):
    """机器人表情 ROS2 节点"""
    
    def __init__(self):
        super().__init__('robot_expression_node')
        
        # 创建订阅者
        self.subscription = self.create_subscription(
            String,
            '/robot/expression',
            self.expression_callback,
            10
        )
        
        # 表情管理器
        self.expression_manager = ExpressionManager()
        self.current_expression = "idle"
        
        # pygame 相关
        self.screen = None
        self.clock = None
        self.running = True
        self.pygame_initialized = False
        
        # 线程锁
        self.lock = threading.Lock()
        
        self.get_logger().info('🤖 Robot Expression Node 已启动')
        self.get_logger().info('📡 订阅话题: /robot/expression')
        self.get_logger().info('可用表情: idle, happy, sad, surprised, angry, confused, sleep, loading, listening, seek, speaking')
        
    def expression_callback(self, msg: String):
        """表情切换回调"""
        expression_name = msg.data.strip().lower()
        
        with self.lock:
            success = self.expression_manager.set_expression_by_name(expression_name)
            
        if success:
            self.current_expression = expression_name
            self.get_logger().info(f'😊 表情切换: {expression_name}')
        else:
            self.get_logger().warn(f'❓ 未知表情: {expression_name}')
            self.get_logger().warn('可用表情: idle, happy, sad, surprised, angry, confused, sleep, loading, listening, seek, speaking')
    
    def init_pygame(self):
        """初始化 pygame"""
        try:
            pygame.init()
            
            # 创建窗口（无边框，适合嵌入式屏幕）
            self.screen = pygame.display.set_mode(
                (SCREEN_SIZE, SCREEN_SIZE),
                pygame.NOFRAME | pygame.DOUBLEBUF | pygame.FULLSCREEN
            )
            pygame.mouse.set_visible(False)
            pygame.display.set_caption("Robot Face - ROS2")
            
            self.clock = pygame.time.Clock()
            self.pygame_initialized = True
            
            self.get_logger().info(f'✅ Pygame 初始化成功 ({SCREEN_SIZE}x{SCREEN_SIZE})')
            return True
            
        except Exception as e:
            self.get_logger().error(f'❌ Pygame 初始化失败: {e}')
            return False
    
    def handle_events(self):
        """处理 pygame 事件"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self.running = False
                elif event.key == pygame.K_SPACE:
                    # 空格键触发眨眼（仅在idle表情有效）
                    pass
    
    def run(self):
        """主循环"""
        if not self.init_pygame():
            return
        
        self.get_logger().info('🎬 表情动画已启动')
        
        while self.running and rclpy.ok():
            # 处理事件
            self.handle_events()
            
            # 计算 delta time
            dt = self.clock.tick(FPS) / 1000.0
            
            # 更新表情（线程安全）
            with self.lock:
                self.expression_manager.update(dt)
                self.expression_manager.draw(self.screen)
            
            # 刷新显示
            pygame.display.flip()
        
        # 清理
        self.cleanup()
    
    def cleanup(self):
        """清理资源"""
        self.get_logger().info('🧹 清理资源...')
        if self.pygame_initialized:
            pygame.quit()
        self.get_logger().info('👋 已退出')


def signal_handler(signum, frame):
    """信号处理"""
    print('\n👋 收到终止信号，正在退出...')
    sys.exit(0)


def main(args=None):
    """入口函数"""
    # 注册信号处理
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # 初始化 ROS2
    rclpy.init(args=args)
    
    node = None
    try:
        node = RobotExpressionNode()
        
        # 在单独的线程中运行 ROS2 事件循环
        ros_thread = threading.Thread(target=lambda: rclpy.spin(node))
        ros_thread.daemon = True
        ros_thread.start()
        
        # 在主线程中运行 pygame
        node.run()
        
    except KeyboardInterrupt:
        print('\n👋 被中断退出')
    except Exception as e:
        print(f'❌ 错误: {e}')
        import traceback
        traceback.print_exc()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        print('👋 ROS2 已关闭')


if __name__ == '__main__':
    main()
