#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情系统

表情列表：
- idle: 待机
- happy: 开心
- sad: 悲伤
- surprised: 惊讶
- angry: 生气
- confused: 困惑
- sleep: 睡觉
- loading: 加载中
- listening: 聆听

示例:
    ros2 run robot_expression expression_node
    ros2 topic pub /robot/expression std_msgs/String "data: 'happy'"
"""

from .expressions import (
    ExpressionType,
    ExpressionManager,
    BaseExpression,
    IdleExpression,
    HappyExpression,
    SadExpression,
    SurprisedExpression,
    AngryExpression,
    ConfusedExpression,
    SleepExpression,
    LoadingExpression,
    ListeningExpression,
    SCREEN_SIZE,
    FPS,
    BG_COLOR,
)

__version__ = "1.0.0"
__all__ = [
    "ExpressionType",
    "ExpressionManager",
    "BaseExpression",
    "IdleExpression",
    "HappyExpression",
    "SadExpression",
    "SurprisedExpression",
    "AngryExpression",
    "ConfusedExpression",
    "SleepExpression",
    "LoadingExpression",
    "ListeningExpression",
    "SCREEN_SIZE",
    "FPS",
    "BG_COLOR",
]