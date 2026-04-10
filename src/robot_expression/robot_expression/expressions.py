#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情系统 - 表情绘制模块
基于v2的蓝紫渐变科技风格

表情列表：
- idle: 待机，随机眨眼，瞳孔微动
- happy: 开心，月牙眼
- sad: 悲伤，下垂眼，可能有眼泪
- surprised: 惊讶，睁大眼，小瞳孔
- angry: 生气，眯眼，眉毛效果
- confused: 困惑，单眼眨眼/不对称
- sleep: 睡觉，闭眼，Zzz呼吸效果
- loading: 加载，旋转圆圈
- listening: 聆听，波纹扩散效果
"""

import pygame
import math
import random
from dataclasses import dataclass
from typing import Tuple, List, Callable, Optional
from enum import Enum, auto

# ==================== 配置参数 ====================
SCREEN_SIZE = 480
FPS = 60

# 颜色配置 (科技感冷色调渐变)
BG_COLOR = (15, 18, 25)  # 深蓝黑背景

# 眼球渐变颜色 - 从中心(亮)到边缘(暗)
EYE_CENTER_COLOR = (250, 252, 255)  # 中心：接近纯白带淡蓝
EYE_MID_COLOR = (200, 220, 240)     # 中间：淡蓝灰
EYE_EDGE_COLOR = (120, 140, 170)    # 边缘：灰蓝色

# 光晕颜色（科技蓝紫）
EYE_GLOW_CENTER = (150, 200, 255, 40)  # 中心光晕
EYE_GLOW_EDGE = (100, 120, 200, 20)    # 边缘光晕

# 瞳孔渐变颜色 - 从深黑中心到边缘虹膜
PUPIL_CENTER = (8, 10, 15)          # 瞳孔中心：极深蓝黑
PUPIL_MID = (25, 35, 55)            # 瞳孔中间：深蓝灰
PUPIL_EDGE = (45, 60, 90)           # 瞳孔边缘：柔和蓝灰

# 虹膜彩色环
IRIS_COLOR = (80, 120, 200, 60)     # 虹膜环：蓝紫色半透明
IRIS_GLOW = (120, 180, 255, 30)     # 虹膜光晕

# 高光颜色
PUPIL_HIGHLIGHT = (255, 255, 255, 220)  # 瞳孔高光
EYE_REFLECTION = (200, 230, 255, 100)   # 眼球反光

# 眼睛位置和大小
EYE_Y_OFFSET = -30  # 眼睛位置偏上
EYE_DISTANCE = 140  # 两眼间距
EYE_RADIUS = 75  # 眼球半径
PUPIL_RADIUS = 32  # 瞳孔半径
IRIS_RADIUS = 40   # 虹膜外半径


class ExpressionType(Enum):
    """表情类型枚举"""
    IDLE = "idle"
    HAPPY = "happy"
    SAD = "sad"
    SURPRISED = "surprised"
    ANGRY = "angry"
    CONFUSED = "confused"
    SLEEP = "sleep"
    LOADING = "loading"
    LISTENING = "listening"


@dataclass
class EyeState:
    """眼睛状态"""
    blink_progress: float = 0.0  # 0=睁眼, 1=闭眼
    is_blinking: bool = False
    blink_speed: float = 0.15
    pupil_offset_x: float = 0.0
    pupil_offset_y: float = 0.0
    target_pupil_x: float = 0.0
    target_pupil_y: float = 0.0
    # 过渡动画用
    transition_progress: float = 1.0  # 1.0 = 完全显示


@dataclass
class TransitionState:
    """表情过渡状态"""
    from_expression: Optional[ExpressionType] = None
    to_expression: ExpressionType = ExpressionType.IDLE
    progress: float = 1.0  # 0.0 ~ 1.0
    duration: float = 0.3  # 过渡时间(秒)
    is_transitioning: bool = False


class BaseExpression:
    """表情基类"""
    
    def __init__(self, name: str):
        self.name = name
        self.left_eye = EyeState()
        self.right_eye = EyeState()
        self.start_time = pygame.time.get_ticks()
        
    def reset(self):
        """重置状态"""
        self.start_time = pygame.time.get_ticks()
        self.left_eye = EyeState()
        self.right_eye = EyeState()
        
    def update(self, dt: float):
        """更新表情状态，子类重写"""
        pass
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        """绘制表情，子类重写"""
        pass
    
    def _lerp_color(self, color1, color2, t):
        """线性插值两个颜色"""
        if len(color1) == 4 and len(color2) == 4:
            return (
                int(color1[0] + (color2[0] - color1[0]) * t),
                int(color1[1] + (color2[1] - color1[1]) * t),
                int(color1[2] + (color2[2] - color1[2]) * t),
                int(color1[3] + (color2[3] - color1[3]) * t)
            )
        else:
            return (
                int(color1[0] + (color2[0] - color1[0]) * t),
                int(color1[1] + (color2[1] - color1[1]) * t),
                int(color1[2] + (color2[2] - color1[2]) * t)
            )
    
    def _draw_radial_gradient_eye(self, screen: pygame.Surface, center_x: int, center_y: int, 
                                   radius: int, height_scale: float = 1.0, 
                                   color_offset: Tuple[int, int, int] = (0, 0, 0)):
        """绘制径向渐变的科技眼球"""
        # 创建临时表面绘制渐变眼球
        eye_size = radius * 2 + 4
        eye_surface = pygame.Surface((eye_size, int(eye_size * height_scale)), pygame.SRCALPHA)
        
        # 使用同心圆创建径向渐变效果
        num_rings = 30
        for i in range(num_rings, -1, -1):
            t = i / num_rings
            r = int(radius * t)
            
            # 根据位置混合颜色
            if t < 0.5:
                local_t = t * 2
                color = self._lerp_color(EYE_CENTER_COLOR, EYE_MID_COLOR, local_t)
            else:
                local_t = (t - 0.5) * 2
                color = self._lerp_color(EYE_MID_COLOR, EYE_EDGE_COLOR, local_t)
            
            # 应用颜色偏移
            color = (
                max(0, min(255, color[0] + color_offset[0])),
                max(0, min(255, color[1] + color_offset[1])),
                max(0, min(255, color[2] + color_offset[2]))
            )
            
            ellipse_rect = pygame.Rect(
                radius - r,
                int(radius * height_scale - r * height_scale),
                r * 2,
                int(r * 2 * height_scale)
            )
            pygame.draw.ellipse(eye_surface, color, ellipse_rect)
        
        blit_x = center_x - radius
        blit_y = center_y - int(radius * height_scale)
        screen.blit(eye_surface, (blit_x, blit_y))
    
    def _draw_gradient_pupil(self, screen: pygame.Surface, center_x: int, center_y: int, 
                              base_radius: int, height_scale: float = 1.0,
                              pupil_scale: float = 1.0, show_highlight: bool = True):
        """绘制渐变瞳孔带虹膜环"""
        scaled_radius = int(base_radius * pupil_scale)
        pupil_surface = pygame.Surface((scaled_radius * 4, scaled_radius * 4), pygame.SRCALPHA)
        pupil_center = scaled_radius * 2
        
        # 1. 绘制虹膜彩色环
        iris_rings = 8
        for i in range(iris_rings, -1, -1):
            t = i / iris_rings
            r = int(IRIS_RADIUS * t * pupil_scale)
            alpha = int(40 * (1 - t * 0.5))
            color = (int(60 + 40 * t), int(100 + 60 * t), int(180 + 50 * t), alpha)
            pygame.draw.circle(pupil_surface, color, (pupil_center, pupil_center), r)
        
        # 2. 绘制瞳孔渐变
        pupil_rings = 15
        for i in range(pupil_rings, -1, -1):
            t = i / pupil_rings
            r = int(scaled_radius * t)
            
            if t < 0.4:
                local_t = t / 0.4
                color = self._lerp_color(PUPIL_CENTER, PUPIL_MID, local_t)
            else:
                local_t = (t - 0.4) / 0.6
                color = self._lerp_color(PUPIL_MID, PUPIL_EDGE, local_t)
            
            pygame.draw.circle(pupil_surface, color, (pupil_center, pupil_center), r)
        
        # 3. 瞳孔中心高亮光点
        if show_highlight:
            highlight_x = pupil_center + int(scaled_radius * 0.35)
            highlight_y = pupil_center - int(scaled_radius * 0.35)
            pygame.draw.circle(pupil_surface, (255, 255, 255, 200), 
                              (highlight_x, highlight_y), int(6 * pupil_scale))
            pygame.draw.circle(pupil_surface, (200, 230, 255, 120), 
                              (highlight_x + 3, highlight_y + 3), int(3 * pupil_scale))
        
        # 应用眨眼压缩并绘制
        scaled_height = int(scaled_radius * 2 * height_scale)
        pupil_scaled = pygame.transform.scale(pupil_surface, 
                                              (scaled_radius * 4, scaled_height * 2))
        blit_x = center_x - scaled_radius * 2
        blit_y = center_y - scaled_height
        screen.blit(pupil_scaled, (blit_x, blit_y))
    
    def _draw_eye_glow(self, screen: pygame.Surface, center_x: int, center_y: int, 
                       glow_radius: int, alpha_mult: float = 1.0):
        """绘制眼睛光晕"""
        glow_surface = pygame.Surface((glow_radius * 2, glow_radius * 2), pygame.SRCALPHA)
        for r in range(glow_radius, 0, -2):
            t = r / glow_radius
            alpha = int(25 * (1 - t) * alpha_mult)
            color = (
                int(120 + 60 * (1 - t)),
                int(150 + 80 * (1 - t)),
                int(220 + 35 * (1 - t)),
                alpha
            )
            pygame.draw.circle(glow_surface, color, (glow_radius, glow_radius), r)
        screen.blit(glow_surface, (center_x - glow_radius, center_y - glow_radius))


class IdleExpression(BaseExpression):
    """待机表情 - 随机眨眼，瞳孔微动"""
    
    def __init__(self):
        super().__init__("idle")
        self.next_blink_time = self._get_next_blink_time()
        self.blink_duration = 200
        self.blink_start_time = 0
        self.next_gaze_time = self._get_next_gaze_time()
        
    def _get_next_blink_time(self) -> int:
        return pygame.time.get_ticks() + random.randint(2000, 6000)
    
    def _get_next_gaze_time(self) -> int:
        return pygame.time.get_ticks() + random.randint(1500, 4000)
    
    def reset(self):
        super().reset()
        self.next_blink_time = self._get_next_blink_time()
        self.next_gaze_time = self._get_next_gaze_time()
    
    def update(self, dt: float):
        current_time = pygame.time.get_ticks()
        
        # 眨眼逻辑
        if not self.left_eye.is_blinking and current_time >= self.next_blink_time:
            self.left_eye.is_blinking = True
            self.right_eye.is_blinking = True
            self.blink_start_time = current_time
            self.blink_duration = random.uniform(150, 300)
        
        if self.left_eye.is_blinking:
            elapsed = current_time - self.blink_start_time
            progress = elapsed / self.blink_duration
            
            if progress >= 1.0:
                self.left_eye.is_blinking = False
                self.right_eye.is_blinking = False
                self.left_eye.blink_progress = 0.0
                self.right_eye.blink_progress = 0.0
                self.next_blink_time = self._get_next_blink_time()
            else:
                self.left_eye.blink_progress = math.sin(progress * math.pi)
                self.right_eye.blink_progress = self.left_eye.blink_progress
        
        # 视线微动
        if current_time >= self.next_gaze_time:
            max_offset = 15
            self.left_eye.target_pupil_x = random.uniform(-max_offset, max_offset)
            self.left_eye.target_pupil_y = random.uniform(-max_offset, max_offset)
            self.right_eye.target_pupil_x = self.left_eye.target_pupil_x
            self.right_eye.target_pupil_y = self.left_eye.target_pupil_y
            self.next_gaze_time = self._get_next_gaze_time()
        
        smooth_factor = 0.08
        self.left_eye.pupil_offset_x += (self.left_eye.target_pupil_x - self.left_eye.pupil_offset_x) * smooth_factor
        self.left_eye.pupil_offset_y += (self.left_eye.target_pupil_y - self.left_eye.pupil_offset_y) * smooth_factor
        self.right_eye.pupil_offset_x = self.left_eye.pupil_offset_x
        self.right_eye.pupil_offset_y = self.left_eye.pupil_offset_y
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        
        # 左眼
        left_x = center_x - EYE_DISTANCE // 2
        height_scale_left = 1.0 - (self.left_eye.blink_progress * 0.95)
        self._draw_eye_glow(screen, left_x, eye_center_y, int(EYE_RADIUS * 1.5))
        self._draw_radial_gradient_eye(screen, left_x, eye_center_y, EYE_RADIUS, height_scale_left)
        
        if height_scale_left > 0.3:
            pupil_x = left_x + self.left_eye.pupil_offset_x
            pupil_y = eye_center_y + self.left_eye.pupil_offset_y * height_scale_left
            self._draw_gradient_pupil(screen, int(pupil_x), int(pupil_y), PUPIL_RADIUS, height_scale_left)
        
        # 右眼
        right_x = center_x + EYE_DISTANCE // 2
        height_scale_right = 1.0 - (self.right_eye.blink_progress * 0.95)
        self._draw_eye_glow(screen, right_x, eye_center_y, int(EYE_RADIUS * 1.5))
        self._draw_radial_gradient_eye(screen, right_x, eye_center_y, EYE_RADIUS, height_scale_right)
        
        if height_scale_right > 0.3:
            pupil_x = right_x + self.right_eye.pupil_offset_x
            pupil_y = eye_center_y + self.right_eye.pupil_offset_y * height_scale_right
            self._draw_gradient_pupil(screen, int(pupil_x), int(pupil_y), PUPIL_RADIUS, height_scale_right)


class HappyExpression(BaseExpression):
    """开心表情 - 月牙眼"""
    
    def __init__(self):
        super().__init__("happy")
        self.anim_offset = 0
        
    def update(self, dt: float):
        self.anim_offset += dt * 3
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 月牙形眼睛 - 使用弧形绘制
        glow_radius = int(EYE_RADIUS * 1.3)
        self._draw_eye_glow(screen, left_x, eye_center_y, glow_radius, 0.8)
        self._draw_eye_glow(screen, right_x, eye_center_y, glow_radius, 0.8)
        
        # 绘制月牙形状（弧线）
        for eye_x in [left_x, right_x]:
            # 绘制微笑弧线
            arc_surface = pygame.Surface((EYE_RADIUS * 3, EYE_RADIUS * 2), pygame.SRCALPHA)
            arc_color = EYE_MID_COLOR
            
            # 使用多个小圆点创建弧线效果
            for angle in range(-60, 61, 5):
                rad = math.radians(angle + 90)  # 从下方开始
                r = EYE_RADIUS * 0.9
                dot_x = int(EYE_RADIUS * 1.5 + r * math.cos(rad))
                dot_y = int(EYE_RADIUS * 0.8 + r * math.sin(rad) * 0.4)  # 压扁形成月牙
                size = int(8 + 4 * math.sin(self.anim_offset))
                pygame.draw.circle(arc_surface, arc_color, (dot_x, dot_y), size)
            
            # 添加闪烁效果
            sparkle_alpha = int(100 + 80 * math.sin(self.anim_offset * 2))
            sparkle_color = (255, 255, 200, sparkle_alpha)
            pygame.draw.circle(arc_surface, sparkle_color, 
                             (EYE_RADIUS * 1.5 + 20, EYE_RADIUS * 0.3), 6)
            
            screen.blit(arc_surface, (eye_x - EYE_RADIUS * 1.5, eye_center_y - EYE_RADIUS))


class SadExpression(BaseExpression):
    """悲伤表情 - 下垂眼，可能有眼泪"""
    
    def __init__(self):
        super().__init__("sad")
        self.tear_y = 0
        self.tear_alpha = 255
        
    def update(self, dt: float):
        self.tear_y += dt * 30
        if self.tear_y > 50:
            self.tear_y = 0
            self.tear_alpha = 255
        self.tear_alpha = max(0, 255 - int(self.tear_y * 4))
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 绘制下垂的眼睛
        for eye_x in [left_x, right_x]:
            # 光晕
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 1.3), 0.6)
            
            # 下垂的眼球（使用压缩变换）
            eye_surface = pygame.Surface((EYE_RADIUS * 2 + 4, EYE_RADIUS * 2 + 4), pygame.SRCALPHA)
            self._draw_radial_gradient_eye(eye_surface, EYE_RADIUS + 2, EYE_RADIUS + 2, EYE_RADIUS)
            
            # 倾斜压缩形成下垂效果
            tilted = pygame.transform.scale(eye_surface, (EYE_RADIUS * 2, int(EYE_RADIUS * 1.4)))
            tilted = pygame.transform.rotate(tilted, -10 if eye_x == left_x else 10)
            
            screen.blit(tilted, (eye_x - EYE_RADIUS - 2, eye_center_y - EYE_RADIUS))
            
            # 绘制小瞳孔
            pupil_y = eye_center_y + 10
            self._draw_gradient_pupil(screen, eye_x, pupil_y, int(PUPIL_RADIUS * 0.8), 0.7)
        
        # 绘制眼泪
        tear_surface = pygame.Surface((12, 16), pygame.SRCALPHA)
        tear_color = (150, 200, 255, self.tear_alpha)
        pygame.draw.ellipse(tear_surface, tear_color, pygame.Rect(0, 0, 12, 16))
        pygame.draw.ellipse(tear_surface, (200, 230, 255, self.tear_alpha // 2), 
                          pygame.Rect(2, 2, 6, 8))
        
        tear_x = right_x + EYE_RADIUS - 10
        tear_y_pos = eye_center_y + EYE_RADIUS * 0.7 + self.tear_y
        screen.blit(tear_surface, (tear_x - 6, int(tear_y_pos)))


class SurprisedExpression(BaseExpression):
    """惊讶表情 - 睁大眼，小瞳孔"""
    
    def __init__(self):
        super().__init__("surprised")
        self.pulse = 0
        
    def update(self, dt: float):
        self.pulse += dt * 8
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET - 10  # 眼睛位置上移表示睁大
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 扩大的眼球
        big_radius = int(EYE_RADIUS * 1.2)
        pulse_scale = 1.0 + 0.05 * math.sin(self.pulse)
        
        for eye_x in [left_x, right_x]:
            # 强烈的光晕
            glow_r = int(big_radius * 1.8 * pulse_scale)
            glow_surface = pygame.Surface((glow_r * 2, glow_r * 2), pygame.SRCALPHA)
            for r in range(glow_r, 0, -3):
                t = r / glow_r
                alpha = int(35 * (1 - t))
                color = (150, 180, 255, alpha)
                pygame.draw.circle(glow_surface, color, (glow_r, glow_r), r)
            screen.blit(glow_surface, (eye_x - glow_r, eye_center_y - glow_r))
            
            # 大眼睛
            self._draw_radial_gradient_eye(screen, eye_x, eye_center_y, 
                                           int(big_radius * pulse_scale))
            
            # 小瞳孔（表示惊讶）
            small_pupil = int(PUPIL_RADIUS * 0.5)
            self._draw_gradient_pupil(screen, eye_x, eye_center_y, small_pupil, 1.0, 1.0, True)
            
            # 额外的高光
            highlight_surface = pygame.Surface((30, 30), pygame.SRCALPHA)
            pygame.draw.circle(highlight_surface, (255, 255, 255, 180), 
                             (15, 15), 10)
            screen.blit(highlight_surface, (eye_x + 25, eye_center_y - 35))


class AngryExpression(BaseExpression):
    """生气表情 - 眯眼，眉毛下压"""
    
    def __init__(self):
        super().__init__("angry")
        self.shake = 0
        
    def update(self, dt: float):
        self.shake += dt * 20
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        shake_offset = math.sin(self.shake) * 1.5
        
        # 眉毛（下压效果）
        eyebrow_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE), pygame.SRCALPHA)
        
        for i, (eye_x, is_left) in enumerate([(left_x, True), (right_x, False)]):
            # 愤怒的眉毛 - 倾斜粗线
            brow_points = []
            if is_left:
                brow_points = [
                    (eye_x - 40, eye_center_y - EYE_RADIUS - 15),
                    (eye_x + 30, eye_center_y - EYE_RADIUS + 5),
                    (eye_x + 35, eye_center_y - EYE_RADIUS + 15),
                    (eye_x - 35, eye_center_y - EYE_RADIUS - 5),
                ]
            else:
                brow_points = [
                    (eye_x + 40, eye_center_y - EYE_RADIUS - 15),
                    (eye_x - 30, eye_center_y - EYE_RADIUS + 5),
                    (eye_x - 35, eye_center_y - EYE_RADIUS + 15),
                    (eye_x + 35, eye_center_y - EYE_RADIUS - 5),
                ]
            
            pygame.draw.polygon(eyebrow_surface, (80, 60, 80), brow_points)
        
        screen.blit(eyebrow_surface, (0, 0))
        
        # 眯起的眼睛
        for eye_x in [left_x, right_x]:
            squint_scale = 0.35  # 眯眼压缩
            
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 1.2), 0.5)
            
            eye_surface = pygame.Surface((EYE_RADIUS * 2 + 4, EYE_RADIUS * 2 + 4), pygame.SRCALPHA)
            self._draw_radial_gradient_eye(eye_surface, EYE_RADIUS + 2, EYE_RADIUS + 2, EYE_RADIUS)
            
            # 水平压缩
            squinted = pygame.transform.scale(eye_surface, 
                                            (EYE_RADIUS * 2, int(EYE_RADIUS * 2 * squint_scale)))
            screen.blit(squinted, (eye_x - EYE_RADIUS - 2, 
                                  eye_center_y - int(EYE_RADIUS * squint_scale) + int(shake_offset)))
            
            # 小瞳孔
            self._draw_gradient_pupil(screen, eye_x, 
                                     eye_center_y + int(shake_offset), 
                                     PUPIL_RADIUS, squint_scale * 0.8)


class ConfusedExpression(BaseExpression):
    """困惑表情 - 单眼眨眼/不对称"""
    
    def __init__(self):
        super().__init__("confused")
        self.question_alpha = 0
        self.blink_timer = 0
        self.left_blinking = False
        
    def update(self, dt: float):
        self.question_alpha = int(128 + 80 * math.sin(pygame.time.get_ticks() / 500))
        
        # 左眼随机眨眼
        self.blink_timer += dt
        if not self.left_blinking and self.blink_timer > 1.5:
            self.left_blinking = True
            self.blink_timer = 0
        elif self.left_blinking and self.blink_timer > 0.3:
            self.left_blinking = False
            self.blink_timer = 0
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 左眼（眨眼或不对称）
        left_scale = 0.3 if self.left_blinking else 1.0
        self._draw_eye_glow(screen, left_x, eye_center_y, int(EYE_RADIUS * 1.3))
        self._draw_radial_gradient_eye(screen, left_x, eye_center_y, EYE_RADIUS, left_scale)
        if left_scale > 0.3:
            self._draw_gradient_pupil(screen, left_x, eye_center_y, PUPIL_RADIUS, left_scale)
        
        # 右眼（正常但偏移）
        right_offset_y = -8
        self._draw_eye_glow(screen, right_x, eye_center_y + right_offset_y, int(EYE_RADIUS * 1.3))
        self._draw_radial_gradient_eye(screen, right_x, eye_center_y + right_offset_y, EYE_RADIUS)
        self._draw_gradient_pupil(screen, right_x, eye_center_y + right_offset_y, 
                                 int(PUPIL_RADIUS * 0.9))
        
        # 问号
        font = pygame.font.SysFont(None, 80)
        question = font.render("?", True, (200, 200, 255))
        question.set_alpha(self.question_alpha)
        screen.blit(question, (center_x - 15, eye_center_y - EYE_RADIUS - 60))


class SleepExpression(BaseExpression):
    """睡觉表情 - 闭眼，Zzz呼吸效果"""
    
    def __init__(self):
        super().__init__("sleep")
        self.zzz_particles = []
        self.breath = 0
        
    def update(self, dt: float):
        self.breath += dt * 2
        
        # 生成Zzz粒子
        if random.random() < 0.03:
            self.zzz_particles.append({
                'x': SCREEN_SIZE // 2 + random.randint(-30, 30),
                'y': SCREEN_SIZE // 2,
                'size': 20,
                'alpha': 255,
                'offset': random.random() * math.pi * 2
            })
        
        # 更新Zzz
        for p in self.zzz_particles[:]:
            p['y'] -= dt * 20
            p['x'] += math.sin(p['y'] / 20 + p['offset']) * 0.5
            p['size'] = min(40, p['size'] + dt * 5)
            p['alpha'] -= dt * 80
            if p['alpha'] <= 0:
                self.zzz_particles.remove(p)
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 呼吸起伏效果
        breath_offset = math.sin(self.breath) * 3
        
        # 闭眼的弧线
        for eye_x in [left_x, right_x]:
            y = eye_center_y + int(breath_offset)
            
            # 闭眼曲线
            arc_surface = pygame.Surface((EYE_RADIUS * 3, EYE_RADIUS * 2), pygame.SRCALPHA)
            arc_color = (180, 200, 230)
            
            for angle in range(-70, 71, 4):
                rad = math.radians(angle + 90)
                r = EYE_RADIUS * 0.85
                dot_x = int(EYE_RADIUS * 1.5 + r * math.cos(rad))
                dot_y = int(EYE_RADIUS * 0.5 - r * math.sin(rad) * 0.25)
                pygame.draw.circle(arc_surface, arc_color, (dot_x, dot_y), 5)
            
            screen.blit(arc_surface, (eye_x - EYE_RADIUS * 1.5, y - EYE_RADIUS))
        
        # Zzz粒子
        font = pygame.font.SysFont(None, 40)
        for p in self.zzz_particles:
            z_text = font.render("Z", True, (200, 220, 255))
            z_text.set_alpha(int(p['alpha']))
            scaled = pygame.transform.scale(z_text, (p['size'], p['size']))
            screen.blit(scaled, (int(p['x'] - p['size']//2), int(p['y'])))


class LoadingExpression(BaseExpression):
    """加载中表情 - 旋转圆圈"""
    
    def __init__(self):
        super().__init__("loading")
        self.angle = 0
        
    def update(self, dt: float):
        self.angle += dt * 180  # 每秒转180度
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 绘制旋转的加载圆圈
        for i, eye_x in enumerate([left_x, right_x]):
            offset_angle = i * 180  # 两眼相位相反
            
            # 外圈
            for j in range(8):
                angle_rad = math.radians(self.angle + offset_angle + j * 45)
                r = EYE_RADIUS * 0.7
                dot_x = eye_x + r * math.cos(angle_rad)
                dot_y = eye_center_y + r * math.sin(angle_rad)
                
                # 渐变色
                alpha = int(100 + 155 * (j / 7))
                color = (100 + j * 10, 150 + j * 10, 255, alpha)
                size = int(6 + 4 * (j / 7))
                
                pygame.draw.circle(screen, color, (int(dot_x), int(dot_y)), size)
            
            # 中心点
            pygame.draw.circle(screen, (150, 200, 255), (eye_x, eye_center_y), 8)


class ListeningExpression(BaseExpression):
    """聆听表情 - 波纹扩散效果"""
    
    def __init__(self):
        super().__init__("listening")
        self.waves = []
        self.last_wave_time = 0
        
    def update(self, dt: float):
        current_time = pygame.time.get_ticks() / 1000.0
        
        # 生成波纹
        if current_time - self.last_wave_time > 0.5:
            self.waves.append({'radius': 10, 'alpha': 255})
            self.last_wave_time = current_time
        
        # 更新波纹
        for wave in self.waves[:]:
            wave['radius'] += dt * 60
            wave['alpha'] -= dt * 200
            if wave['alpha'] <= 0:
                self.waves.remove(wave)
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        # 绘制专注的眼睛
        for eye_x in [left_x, right_x]:
            # 强烈光晕
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 2), 1.2)
            self._draw_radial_gradient_eye(screen, eye_x, eye_center_y, EYE_RADIUS)
            self._draw_gradient_pupil(screen, eye_x, eye_center_y, PUPIL_RADIUS, 1.0, 1.0, True)
        
        # 波纹效果（从中心扩散）
        for wave in self.waves:
            for eye_x in [left_x, right_x]:
                wave_surface = pygame.Surface((wave['radius'] * 2, wave['radius'] * 2), pygame.SRCALPHA)
                alpha = max(0, min(255, int(wave['alpha'])))
                color = (100, 180, 255, alpha // 3)
                pygame.draw.circle(wave_surface, color, (wave['radius'], wave['radius']), 
                                 wave['radius'], 3)
                screen.blit(wave_surface, (eye_x - wave['radius'], eye_center_y - wave['radius']))
        
        # 中心连接波纹
        if self.waves:
            wave = self.waves[-1]
            mid_x = (left_x + right_x) // 2
            wave_surf = pygame.Surface((wave['radius'] * 2, wave['radius'] * 2), pygame.SRCALPHA)
            alpha = max(0, min(255, int(wave['alpha'])))
            color = (150, 200, 255, alpha // 4)
            pygame.draw.circle(wave_surf, color, (wave['radius'], wave['radius']), 
                             wave['radius'], 2)
            screen.blit(wave_surf, (mid_x - wave['radius'], eye_center_y - wave['radius'] + 50))


class ExpressionManager:
    """表情管理器 - 管理表情切换和过渡"""
    
    def __init__(self):
        self.expressions = {
            ExpressionType.IDLE: IdleExpression(),
            ExpressionType.HAPPY: HappyExpression(),
            ExpressionType.SAD: SadExpression(),
            ExpressionType.SURPRISED: SurprisedExpression(),
            ExpressionType.ANGRY: AngryExpression(),
            ExpressionType.CONFUSED: ConfusedExpression(),
            ExpressionType.SLEEP: SleepExpression(),
            ExpressionType.LOADING: LoadingExpression(),
            ExpressionType.LISTENING: ListeningExpression(),
        }
        self.current_expression = self.expressions[ExpressionType.IDLE]
        self.transition = TransitionState()
        self.screen = None
        self.mask_surface = None
        self._create_mask()
        
    def _create_mask(self):
        """创建圆形遮罩"""
        self.mask_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE), pygame.SRCALPHA)
        center = SCREEN_SIZE // 2
        radius = SCREEN_SIZE // 2 - 2
        
        self.mask_surface.fill((0, 0, 0, 0))
        for y in range(SCREEN_SIZE):
            for x in range(SCREEN_SIZE):
                dist = math.sqrt((x - center) ** 2 + (y - center) ** 2)
                if dist > radius:
                    self.mask_surface.set_at((x, y), BG_COLOR)
    
    def set_expression(self, expr_type: ExpressionType, transition_duration: float = 0.3):
        """切换表情"""
        if expr_type not in self.expressions:
            return False
        
        if self.current_expression != self.expressions[expr_type]:
            self.transition.from_expression = None
            for et, expr in self.expressions.items():
                if expr == self.current_expression:
                    self.transition.from_expression = et
                    break
            
            self.transition.to_expression = expr_type
            self.transition.progress = 0.0
            self.transition.duration = transition_duration
            self.transition.is_transitioning = True
            
            # 重置新表情
            self.expressions[expr_type].reset()
            
        return True
    
    def set_expression_by_name(self, name: str, transition_duration: float = 0.3) -> bool:
        """通过名称切换表情"""
        try:
            expr_type = ExpressionType(name.lower())
            return self.set_expression(expr_type, transition_duration)
        except ValueError:
            return False
    
    def update(self, dt: float):
        """更新当前表情"""
        # 更新过渡
        if self.transition.is_transitioning:
            self.transition.progress += dt / self.transition.duration
            if self.transition.progress >= 1.0:
                self.transition.progress = 1.0
                self.transition.is_transitioning = False
                if self.transition.to_expression:
                    self.current_expression = self.expressions[self.transition.to_expression]
        
        # 更新当前表情
        self.current_expression.update(dt)
    
    def draw(self, screen: pygame.Surface):
        """绘制当前表情"""
        self.screen = screen
        center_x = SCREEN_SIZE // 2
        center_y = SCREEN_SIZE // 2
        
        # 清空背景
        screen.fill(BG_COLOR)
        
        # 绘制当前表情
        self.current_expression.draw(screen, center_x, center_y)
        
        # 绘制过渡效果（淡入淡出）
        if self.transition.is_transitioning and self.transition.from_expression:
            from_expr = self.expressions[self.transition.from_expression]
            # 创建过渡表面
            trans_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE), pygame.SRCALPHA)
            from_expr.draw(trans_surface, center_x, center_y)
            
            fade_alpha = int(255 * (1.0 - self.transition.progress))
            trans_surface.set_alpha(fade_alpha)
            screen.blit(trans_surface, (0, 0))
        
        # 绘制科技感装饰
        self._draw_tech_details(screen)
        
        # 应用圆形遮罩
        screen.blit(self.mask_surface, (0, 0))
    
    def _draw_tech_details(self, screen: pygame.Surface):
        """绘制科技感装饰元素"""
        # 扫描线效果
        line_y = (pygame.time.get_ticks() // 20) % SCREEN_SIZE
        scan_surface = pygame.Surface((SCREEN_SIZE, 2), pygame.SRCALPHA)
        scan_surface.fill((100, 180, 255, 10))
        screen.blit(scan_surface, (0, line_y))
        
        # 底部状态指示灯
        indicator_y = SCREEN_SIZE - 40
        pulse = (math.sin(pygame.time.get_ticks() / 400) + 1) / 2
        indicator_alpha = int(80 + 100 * pulse)
        
        center = SCREEN_SIZE // 2
        for i, offset in enumerate([-30, 0, 30]):
            x = center + offset
            if i == 1:
                color = (100, 220, 255, indicator_alpha)
            else:
                side_alpha = int(40 + 30 * pulse)
                color = (80, 150, 200, side_alpha)
            indicator_surface = pygame.Surface((8, 8), pygame.SRCALPHA)
            pygame.draw.circle(indicator_surface, color, (4, 4), 4)
            screen.blit(indicator_surface, (x - 4, indicator_y - 4))
    
    def get_current_expression_name(self) -> str:
        """获取当前表情名称"""
        return self.current_expression.name


# 导出
__all__ = [
    'ExpressionType',
    'ExpressionManager',
    'BaseExpression',
    'IdleExpression',
    'HappyExpression',
    'SadExpression',
    'SurprisedExpression',
    'AngryExpression',
    'ConfusedExpression',
    'SleepExpression',
    'LoadingExpression',
    'ListeningExpression',
    'SCREEN_SIZE',
    'FPS',
    'BG_COLOR',
]