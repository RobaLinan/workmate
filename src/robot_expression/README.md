# ROS2 机器人表情系统

基于 Pygame 和 ROS2 的机器人表情显示系统，适配 480x480 圆形屏幕，采用蓝紫渐变科技风格。

## 功能特性

### 表情列表

| 表情 | 名称 | 描述 |
|------|------|------|
| 😐 | `idle` | 待机 - 随机眨眼，瞳孔微动 |
| 😊 | `happy` | 开心 - 月牙形笑眼，闪烁效果 |
| 😢 | `sad` | 悲伤 - 下垂眼，眼泪滴落 |
| 😲 | `surprised` | 惊讶 - 睁大眼，小瞳孔，脉冲光晕 |
| 😠 | `angry` | 生气 - 眯眼，眉毛下压，微震动 |
| 🤔 | `confused` | 困惑 - 单眼眨眼，不对称，问号 |
| 😴 | `sleep` | 睡觉 - 闭眼弧线，Zzz 粒子效果 |
| ⏳ | `loading` | 加载 - 旋转圆圈，渐变动画 |
| 👂 | `listening` | 聆听 - 专注眼神，波纹扩散 |

### 设计风格

- **颜色主题**: 蓝紫冷色调科技感渐变
- **渐变效果**: 眼球径向渐变，虹膜细节，高光反射
- **动画效果**: 平滑过渡，呼吸效果，粒子系统
- **屏幕适配**: 480x480 圆形屏幕，带圆形遮罩

## 安装

### 依赖

```bash
# Python 依赖
pip install pygame

# ROS2 依赖（假设已安装 ROS2）
# 需要 rclpy, std_msgs
```

### 工作空间设置

```bash
# 进入 ROS2 工作空间
cd ~/ros2_ws/src

# 创建软链接或复制包
ln -s ~/.openclaw/workspace/robot_expression robot_expression

# 编译
cd ~/ros2_ws
colcon build --packages-select robot_expression

#  source 环境
source install/setup.bash
```

### 包结构

```
robot_expression/
├── __init__.py          # 包初始化
├── expressions.py       # 表情绘制逻辑
├── ros_node.py          # ROS2 节点主程序
├── launch.py            # 启动文件
└── README.md            # 使用说明
```

## 使用

### 启动节点

```bash
# 方式1: 直接运行
ros2 run robot_expression expression_node

# 方式2: 使用 launch 文件
ros2 launch robot_expression launch.py
```

### 切换表情

```bash
# 发布表情切换命令
ros2 topic pub /robot/expression std_msgs/String "data: 'happy'"

# 使用循环发布（测试用）
ros2 topic pub /robot/expression std_msgs/String "data: 'happy'" --once

# 持续切换（每2秒切换一次）
while true; do
    ros2 topic pub /robot/expression std_msgs/String "data: 'happy'" --once
    sleep 2
    ros2 topic pub /robot/expression std_msgs/String "data: 'sad'" --once
    sleep 2
done
```

### 查看可用话题

```bash
# 查看话题列表
ros2 topic list

# 查看话题信息
ros2 topic info /robot/expression

# 查看话题数据
ros2 topic echo /robot/expression
```

## 编程接口

### Python API

```python
from robot_expression import ExpressionManager, ExpressionType
import pygame

# 初始化
pygame.init()
screen = pygame.display.set_mode((480, 480))
manager = ExpressionManager()

# 切换表情
manager.set_expression(ExpressionType.HAPPY)

# 或者通过名称
manager.set_expression_by_name("surprised")

# 在主循环中更新和绘制
clock = pygame.time.Clock()
running = True
while running:
    dt = clock.tick(60) / 1000.0
    manager.update(dt)
    manager.draw(screen)
    pygame.display.flip()
```

### 自定义表情

继承 `BaseExpression` 类实现自定义表情：

```python
from robot_expression import BaseExpression

class CustomExpression(BaseExpression):
    def __init__(self):
        super().__init__("custom")
        
    def update(self, dt: float):
        # 更新动画状态
        pass
        
    def draw(self, screen, center_x, center_y):
        # 绘制表情
        pass

# 注册到管理器
manager.expressions[ExpressionType.CUSTOM] = CustomExpression()
```

## 配置参数

在 `expressions.py` 中可以修改以下参数：

```python
SCREEN_SIZE = 480          # 屏幕尺寸
FPS = 60                   # 帧率
BG_COLOR = (15, 18, 25)    # 背景色
EYE_RADIUS = 75            # 眼球半径
EYE_DISTANCE = 140         # 两眼间距
EYE_Y_OFFSET = -30         # 眼睛垂直偏移
```

## 按键控制

当窗口激活时：

- `ESC` - 退出程序
- `空格` - 触发眨眼（仅在 idle 表情）

## 故障排除

### Pygame 初始化失败

```bash
# 检查显示环境
echo $DISPLAY

# 如果是远程连接，需要设置
export DISPLAY=:0
```

### ROS2 节点无法启动

```bash
# 检查环境
source /opt/ros/humble/setup.bash  # 根据实际版本调整
source ~/ros2_ws/install/setup.bash

# 检查包是否存在
ros2 pkg list | grep robot_expression
```

### 表情切换无响应

```bash
# 检查话题是否正确发布
ros2 topic echo /robot/expression

# 检查节点是否订阅
ros2 node info /robot_expression_node
```

## 系统架构

```
┌─────────────────────────────────────────┐
│           User / Application            │
└─────────────┬───────────────────────────┘
              │ ros2 topic pub
              ▼
┌─────────────────────────────────────────┐
│      /robot/expression (String)         │
└─────────────┬───────────────────────────┘
              │
              ▼
┌─────────────────────────────────────────┐
│      RobotExpressionNode (ROS2)         │
│  ┌─────────────────────────────────┐    │
│  │      ExpressionManager          │    │
│  │  ┌─────────┐    ┌─────────┐    │    │
│  │  │  idle   │    │  happy  │    │    │
│  │  └─────────┘    └─────────┘    │    │
│  │  ┌─────────┐    ┌─────────┐    │    │
│  │  │   sad   │    │  ...    │    │    │
│  │  └─────────┘    └─────────┘    │    │
│  └─────────────────────────────────┘    │
└─────────────┬───────────────────────────┘
              │ pygame
              ▼
┌─────────────────────────────────────────┐
│      480x480 圆形屏幕显示               │
└─────────────────────────────────────────┘
```

## 版本历史

- **v1.0.0** - 初始版本
  - 9 种基础表情
  - ROS2 集成
  - 平滑过渡动画
  - 圆形屏幕适配

## 许可证

MIT License

## 作者

基于 robot_face_v2.py 风格开发
