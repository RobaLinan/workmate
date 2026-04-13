#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 启动文件 - 启动机器人表情节点

使用方法:
    ros2 launch robot_expression robot_expression.launch.py
    
或从命令行直接运行:
    python3 launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述"""
    return LaunchDescription([
        Node(
            package='robot_expression',
            executable='expression_node',
            name='robot_expression_node',
            output='screen',
            parameters=[],
            remappings=[
                # 可以在这里重映射话题
                # ('/robot/expression', '/custom/expression'),
            ]
        )
    ])


# 如果直接运行此文件
if __name__ == '__main__':
    import subprocess
    import sys
    
    print("🚀 启动机器人表情节点...")
    print("💡 提示: 建议使用 'ros2 launch robot_expression robot_expression.launch.py'")
    
    # 尝试使用 ros2 launch 启动
    try:
        result = subprocess.run(
            ['ros2', 'launch', 'robot_expression', 'launch.py'],
            capture_output=False
        )
        sys.exit(result.returncode)
    except FileNotFoundError:
        print("❌ 未找到 ros2 命令，请确保 ROS2 已正确安装")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n👋 已取消")
        sys.exit(0)
