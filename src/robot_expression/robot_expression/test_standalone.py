#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机器人表情系统 - 独立测试脚本
无需 ROS2，直接使用 Pygame 预览所有表情

按键控制:
    1-9: 切换表情
    1: idle     2: happy    3: sad
    4: surprised 5: angry   6: confused
    7: sleep    8: loading  9: listening
    
    SPACE: 手动触发眨眼
    ESC/Q: 退出
"""

import pygame
import sys
import signal

# 导入表情模块
from expressions import (
    ExpressionManager, ExpressionType,
    SCREEN_SIZE, FPS, BG_COLOR
)


class ExpressionTester:
    """表情测试器"""
    
    def __init__(self):
        pygame.init()
        
        # 创建窗口
        self.screen = pygame.display.set_mode(
            (SCREEN_SIZE, SCREEN_SIZE),
            pygame.DOUBLEBUF
        )
        pygame.display.set_caption("Robot Expression Tester")
        
        self.clock = pygame.time.Clock()
        self.running = True
        
        # 表情管理器
        self.manager = ExpressionManager()
        self.current_expr_name = "idle"
        
        # 表情映射
        self.key_map = {
            pygame.K_1: (ExpressionType.IDLE, "idle"),
            pygame.K_2: (ExpressionType.HAPPY, "happy"),
            pygame.K_3: (ExpressionType.SAD, "sad"),
            pygame.K_4: (ExpressionType.SURPRISED, "surprised"),
            pygame.K_5: (ExpressionType.ANGRY, "angry"),
            pygame.K_6: (ExpressionType.CONFUSED, "confused"),
            pygame.K_7: (ExpressionType.SLEEP, "sleep"),
            pygame.K_8: (ExpressionType.LOADING, "loading"),
            pygame.K_9: (ExpressionType.LISTENING, "listening"),
        }
        
        # 字体
        self.font = pygame.font.SysFont(None, 24)
        
    def handle_events(self):
        """处理输入"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
                
            elif event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_ESCAPE, pygame.K_q):
                    self.running = False
                    
                elif event.key in self.key_map:
                    expr_type, name = self.key_map[event.key]
                    self.manager.set_expression(expr_type)
                    self.current_expr_name = name
                    print(f"切换到表情: {name}")
                    
                elif event.key == pygame.K_SPACE:
                    print("手动眨眼触发")
                    
                elif event.key == pygame.K_0:
                    # 自动循环演示
                    self.auto_demo = True
                    self.demo_start_time = pygame.time.get_ticks()
    
    def draw_ui(self):
        """绘制 UI 信息"""
        # 表情名称
        text = self.font.render(f"Expression: {self.current_expr_name}", True, (200, 220, 255))
        self.screen.blit(text, (10, 10))
        
        # 操作提示
        hint_text = "1-9:切换 | SPACE:眨眼 | ESC:退出"
        text = self.font.render(hint_text, True, (150, 170, 200))
        self.screen.blit(text, (10, SCREEN_SIZE - 30))
    
    def run(self):
        """主循环"""
        print("=" * 50)
        print("🤖 机器人表情系统 - 测试模式")
        print("=" * 50)
        print("\n按键说明:")
        print("  1 - idle      (待机)")
        print("  2 - happy     (开心)")
        print("  3 - sad       (悲伤)")
        print("  4 - surprised (惊讶)")
        print("  5 - angry     (生气)")
        print("  6 - confused  (困惑)")
        print("  7 - sleep     (睡觉)")
        print("  8 - loading   (加载)")
        print("  9 - listening (聆听)")
        print("\n  SPACE - 手动眨眼")
        print("  ESC/Q - 退出")
        print("=" * 50)
        
        while self.running:
            dt = self.clock.tick(FPS) / 1000.0
            
            self.handle_events()
            
            # 更新
            self.manager.update(dt)
            
            # 绘制
            self.manager.draw(self.screen)
            self.draw_ui()
            
            pygame.display.flip()
        
        pygame.quit()
        print("\n👋 已退出")


def signal_handler(signum, frame):
    """信号处理"""
    print('\n👋 收到终止信号')
    sys.exit(0)


def main():
    """入口函数"""
    signal.signal(signal.SIGINT, signal_handler)
    
    try:
        tester = ExpressionTester()
        tester.run()
    except KeyboardInterrupt:
        print('\n👋 被中断退出')
        pygame.quit()
    except Exception as e:
        print(f'❌ 错误: {e}')
        import traceback
        traceback.print_exc()
        pygame.quit()
        sys.exit(1)


if __name__ == '__main__':
    main()
