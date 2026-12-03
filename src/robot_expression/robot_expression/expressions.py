#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情系统 - 表情绘制模块 (图章缓存极致优化版)
基于v2的蓝紫渐变科技风格
"""

import pygame
import math
import random
from dataclasses import dataclass
from typing import Tuple, List, Callable, Optional
from enum import Enum, auto

# ==================== 配置参数 ====================
SCREEN_SIZE = 480
FPS = 30  # 👈 优化后可以轻松开到 30 或 60 帧

# 颜色配置 (科技感冷色调渐变)
BG_COLOR = (15, 18, 25)  # 深蓝黑背景

# 眼球渐变颜色
EYE_CENTER_COLOR = (250, 252, 255)
EYE_MID_COLOR = (200, 220, 240)
EYE_EDGE_COLOR = (120, 140, 170)

# 光晕颜色
EYE_GLOW_CENTER = (150, 200, 255, 40)
EYE_GLOW_EDGE = (100, 120, 200, 20)

# 瞳孔渐变颜色
PUPIL_CENTER = (8, 10, 15)
PUPIL_MID = (25, 35, 55)
PUPIL_EDGE = (45, 60, 90)

# 虹膜彩色环
IRIS_COLOR = (80, 120, 200, 60)
IRIS_GLOW = (120, 180, 255, 30)

# 高光颜色
PUPIL_HIGHLIGHT = (255, 255, 255, 220)
EYE_REFLECTION = (200, 230, 255, 100)

# 眼睛位置和大小
EYE_Y_OFFSET = -30
EYE_DISTANCE = 140
EYE_RADIUS = 75
PUPIL_RADIUS = 32
IRIS_RADIUS = 40

class ExpressionType(Enum):
    IDLE = "idle"
    HAPPY = "happy"
    SAD = "sad"
    SURPRISED = "surprised"
    ANGRY = "angry"
    CONFUSED = "confused"
    SLEEP = "sleep"
    LOADING = "loading"
    LISTENING = "listening"
    SEEK = "seek"

@dataclass
class EyeState:
    blink_progress: float = 0.0 
    is_blinking: bool = False
    blink_speed: float = 0.15
    pupil_offset_x: float = 0.0
    pupil_offset_y: float = 0.0
    target_pupil_x: float = 0.0
    target_pupil_y: float = 0.0
    transition_progress: float = 1.0 

@dataclass
class TransitionState:
    from_expression: Optional[ExpressionType] = None
    to_expression: ExpressionType = ExpressionType.IDLE
    progress: float = 1.0 
    duration: float = 0.3 
    is_transitioning: bool = False

class BaseExpression:
    """表情基类 - 包含高度优化的图章缓存渲染器"""
    
    # 全类共享的表面缓存，极大降低CPU消耗
    _surface_cache = {}
    
    def __init__(self, name: str):
        self.name = name
        self.left_eye = EyeState()
        self.right_eye = EyeState()
        self.start_time = pygame.time.get_ticks()
        
    def reset(self):
        self.start_time = pygame.time.get_ticks()
        self.left_eye = EyeState()
        self.right_eye = EyeState()
        
    def update(self, dt: float):
        pass
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        pass
    
    def _lerp_color(self, color1, color2, t):
        if len(color1) == 4 and len(color2) == 4:
            return (
                int(color1[0] + (color2[0] - color1[0]) * t),
                int(color1[1] + (color2[1] - color1[1]) * t),
                int(color1[2] + (color2[2] - color1[2]) * t),
                int(color1[3] + (color2[3] - color1[3]) * t)
            )
        return (
            int(color1[0] + (color2[0] - color1[0]) * t),
            int(color1[1] + (color2[1] - color1[1]) * t),
            int(color1[2] + (color2[2] - color1[2]) * t)
        )
    
    # ================= 核心优化区：图章生成器 =================

    def _get_cached_eye(self, radius: int) -> pygame.Surface:
        key = f"eye_{radius}"
        if key not in self._surface_cache:
            eye_size = radius * 2 + 4
            surf = pygame.Surface((eye_size, eye_size), pygame.SRCALPHA)
            num_rings = 30
            for i in range(num_rings, -1, -1):
                t = i / num_rings
                r = int(radius * t)
                if t < 0.5:
                    color = self._lerp_color(EYE_CENTER_COLOR, EYE_MID_COLOR, t * 2)
                else:
                    color = self._lerp_color(EYE_MID_COLOR, EYE_EDGE_COLOR, (t - 0.5) * 2)
                pygame.draw.circle(surf, color, (radius + 2, radius + 2), r)
            self._surface_cache[key] = surf
        return self._surface_cache[key]

    def _get_cached_pupil(self, scaled_radius: int, show_highlight: bool) -> pygame.Surface:
        key = f"pupil_{scaled_radius}_{show_highlight}"
        if key not in self._surface_cache:
            surf = pygame.Surface((scaled_radius * 4, scaled_radius * 4), pygame.SRCALPHA)
            pupil_center = scaled_radius * 2
            
            iris_rings = 8
            scale_factor = scaled_radius / PUPIL_RADIUS if PUPIL_RADIUS else 1
            for i in range(iris_rings, -1, -1):
                t = i / iris_rings
                r = int(IRIS_RADIUS * t * scale_factor)
                alpha = int(40 * (1 - t * 0.5))
                color = (int(60 + 40 * t), int(100 + 60 * t), int(180 + 50 * t), alpha)
                pygame.draw.circle(surf, color, (pupil_center, pupil_center), r)
            
            pupil_rings = 15
            for i in range(pupil_rings, -1, -1):
                t = i / pupil_rings
                r = int(scaled_radius * t)
                if t < 0.4:
                    color = self._lerp_color(PUPIL_CENTER, PUPIL_MID, t / 0.4)
                else:
                    color = self._lerp_color(PUPIL_MID, PUPIL_EDGE, (t - 0.4) / 0.6)
                pygame.draw.circle(surf, color, (pupil_center, pupil_center), r)
            
            if show_highlight:
                hx = pupil_center + int(scaled_radius * 0.35)
                hy = pupil_center - int(scaled_radius * 0.35)
                pygame.draw.circle(surf, (255, 255, 255, 200), (hx, hy), int(6 * scale_factor))
                pygame.draw.circle(surf, (200, 230, 255, 120), (hx + 3, hy + 3), int(3 * scale_factor))
            
            self._surface_cache[key] = surf
        return self._surface_cache[key]

    def _get_cached_glow(self, glow_radius: int, alpha_mult: float) -> pygame.Surface:
        key = f"glow_{glow_radius}_{alpha_mult:.2f}"
        if key not in self._surface_cache:
            surf = pygame.Surface((glow_radius * 2, glow_radius * 2), pygame.SRCALPHA)
            for r in range(glow_radius, 0, -2):
                t = r / glow_radius
                alpha = int(25 * (1 - t) * alpha_mult)
                color = (
                    int(120 + 60 * (1 - t)),
                    int(150 + 80 * (1 - t)),
                    int(220 + 35 * (1 - t)),
                    max(0, min(255, alpha))
                )
                pygame.draw.circle(surf, color, (glow_radius, glow_radius), r)
            self._surface_cache[key] = surf
        return self._surface_cache[key]

    # ================= 高速绘制接口 =================

    def _draw_radial_gradient_eye(self, screen: pygame.Surface, center_x: int, center_y: int, 
                                   radius: int, height_scale: float = 1.0, 
                                   color_offset: Tuple[int, int, int] = (0, 0, 0)):
        base_surf = self._get_cached_eye(radius)
        w = base_surf.get_width()
        h = int(base_surf.get_height() * height_scale)
        if h < 1: h = 1  # 防止缩放报错
        
        surf_to_draw = pygame.transform.scale(base_surf, (w, h)) if height_scale != 1.0 else base_surf
        screen.blit(surf_to_draw, (center_x - w // 2, center_y - h // 2))
    
    def _draw_gradient_pupil(self, screen: pygame.Surface, center_x: int, center_y: int, 
                              base_radius: int, height_scale: float = 1.0,
                              pupil_scale: float = 1.0, show_highlight: bool = True):
        scaled_radius = int(base_radius * pupil_scale)
        base_surf = self._get_cached_pupil(scaled_radius, show_highlight)
        
        w = base_surf.get_width()
        h = int(base_surf.get_height() * height_scale)
        if h < 1: h = 1
        
        surf_to_draw = pygame.transform.scale(base_surf, (w, h)) if height_scale != 1.0 else base_surf
        screen.blit(surf_to_draw, (center_x - w // 2, center_y - h // 2))
    
    def _draw_eye_glow(self, screen: pygame.Surface, center_x: int, center_y: int, 
                       glow_radius: int, alpha_mult: float = 1.0):
        surf = self._get_cached_glow(glow_radius, alpha_mult)
        screen.blit(surf, (center_x - glow_radius, center_y - glow_radius))

# ----------------- 以下表情逻辑保持原样 -----------------

class IdleExpression(BaseExpression):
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
        left_x = center_x - EYE_DISTANCE // 2
        height_scale_left = 1.0 - (self.left_eye.blink_progress * 0.95)
        self._draw_eye_glow(screen, left_x, eye_center_y, int(EYE_RADIUS * 1.5))
        self._draw_radial_gradient_eye(screen, left_x, eye_center_y, EYE_RADIUS, height_scale_left)
        if height_scale_left > 0.3:
            pupil_x = left_x + self.left_eye.pupil_offset_x
            pupil_y = eye_center_y + self.left_eye.pupil_offset_y * height_scale_left
            self._draw_gradient_pupil(screen, int(pupil_x), int(pupil_y), PUPIL_RADIUS, height_scale_left)
        
        right_x = center_x + EYE_DISTANCE // 2
        height_scale_right = 1.0 - (self.right_eye.blink_progress * 0.95)
        self._draw_eye_glow(screen, right_x, eye_center_y, int(EYE_RADIUS * 1.5))
        self._draw_radial_gradient_eye(screen, right_x, eye_center_y, EYE_RADIUS, height_scale_right)
        if height_scale_right > 0.3:
            pupil_x = right_x + self.right_eye.pupil_offset_x
            pupil_y = eye_center_y + self.right_eye.pupil_offset_y * height_scale_right
            self._draw_gradient_pupil(screen, int(pupil_x), int(pupil_y), PUPIL_RADIUS, height_scale_right)

class SeekExpression(IdleExpression):
    """找猫/巡视：瞳孔左右缓慢扫视（复用 Idle 的绘制与眨眼）"""

    def __init__(self):
        super().__init__()
        self.name = "seek"
        self.scan_t = 0.0

    def update(self, dt: float):
        super().update(dt)  # 保留随机眨眼
        self.scan_t += dt
        offset = math.sin(self.scan_t * 2.2) * 26.0
        self.left_eye.target_pupil_x = offset
        self.right_eye.target_pupil_y = 0.0
        self.right_eye.target_pupil_x = offset
        self.left_eye.target_pupil_y = 0.0


class HappyExpression(BaseExpression):
    def __init__(self):
        super().__init__("happy")
        self.anim_offset = 0
        
    def update(self, dt: float):
        self.anim_offset += dt * 3
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        glow_radius = int(EYE_RADIUS * 1.3)
        self._draw_eye_glow(screen, left_x, eye_center_y, glow_radius, 0.8)
        self._draw_eye_glow(screen, right_x, eye_center_y, glow_radius, 0.8)
        
        for eye_x in [left_x, right_x]:
            arc_surface = pygame.Surface((EYE_RADIUS * 3, EYE_RADIUS * 2), pygame.SRCALPHA)
            arc_color = EYE_MID_COLOR
            for angle in range(-60, 61, 5):
                rad = math.radians(angle + 90)
                r = EYE_RADIUS * 0.9
                dot_x = int(EYE_RADIUS * 1.5 + r * math.cos(rad))
                dot_y = int(EYE_RADIUS * 0.8 + r * math.sin(rad) * 0.4)
                size = int(8 + 4 * math.sin(self.anim_offset))
                pygame.draw.circle(arc_surface, arc_color, (dot_x, dot_y), size)
            
            sparkle_alpha = int(100 + 80 * math.sin(self.anim_offset * 2))
            sparkle_color = (255, 255, 200, sparkle_alpha)
            pygame.draw.circle(arc_surface, sparkle_color, 
                             (EYE_RADIUS * 1.5 + 20, EYE_RADIUS * 0.3), 6)
            screen.blit(arc_surface, (eye_x - EYE_RADIUS * 1.5, eye_center_y - EYE_RADIUS))

class SadExpression(BaseExpression):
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
        
        for eye_x in [left_x, right_x]:
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 1.3), 0.6)
            
            eye_surface = pygame.Surface((EYE_RADIUS * 2 + 4, EYE_RADIUS * 2 + 4), pygame.SRCALPHA)
            self._draw_radial_gradient_eye(eye_surface, EYE_RADIUS + 2, EYE_RADIUS + 2, EYE_RADIUS)
            
            tilted = pygame.transform.scale(eye_surface, (EYE_RADIUS * 2, int(EYE_RADIUS * 1.4)))
            tilted = pygame.transform.rotate(tilted, -10 if eye_x == left_x else 10)
            
            screen.blit(tilted, (eye_x - EYE_RADIUS - 2, eye_center_y - EYE_RADIUS))
            pupil_y = eye_center_y + 10
            self._draw_gradient_pupil(screen, eye_x, pupil_y, int(PUPIL_RADIUS * 0.8), 0.7)
        
        tear_surface = pygame.Surface((12, 16), pygame.SRCALPHA)
        tear_color = (150, 200, 255, self.tear_alpha)
        pygame.draw.ellipse(tear_surface, tear_color, pygame.Rect(0, 0, 12, 16))
        pygame.draw.ellipse(tear_surface, (200, 230, 255, self.tear_alpha // 2), 
                          pygame.Rect(2, 2, 6, 8))
        tear_x = right_x + EYE_RADIUS - 10
        tear_y_pos = eye_center_y + EYE_RADIUS * 0.7 + self.tear_y
        screen.blit(tear_surface, (tear_x - 6, int(tear_y_pos)))

class SurprisedExpression(BaseExpression):
    def __init__(self):
        super().__init__("surprised")
        self.pulse = 0
        
    def update(self, dt: float):
        self.pulse += dt * 8
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET - 10 
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        big_radius = int(EYE_RADIUS * 1.2)
        pulse_scale = 1.0 + 0.05 * math.sin(self.pulse)
        
        for eye_x in [left_x, right_x]:
            glow_r = int(big_radius * 1.8 * pulse_scale)
            # 惊讶表情的光晕动态太强，暂不走缓存，但它是单次循环，性能影响小
            glow_surface = pygame.Surface((glow_r * 2, glow_r * 2), pygame.SRCALPHA)
            for r in range(glow_r, 0, -3):
                t = r / glow_r
                alpha = int(35 * (1 - t))
                color = (150, 180, 255, alpha)
                pygame.draw.circle(glow_surface, color, (glow_r, glow_r), r)
            screen.blit(glow_surface, (eye_x - glow_r, eye_center_y - glow_r))
            
            self._draw_radial_gradient_eye(screen, eye_x, eye_center_y, 
                                           int(big_radius * pulse_scale))
            
            small_pupil = int(PUPIL_RADIUS * 0.5)
            self._draw_gradient_pupil(screen, eye_x, eye_center_y, small_pupil, 1.0, 1.0, True)
            
            highlight_surface = pygame.Surface((30, 30), pygame.SRCALPHA)
            pygame.draw.circle(highlight_surface, (255, 255, 255, 180), (15, 15), 10)
            screen.blit(highlight_surface, (eye_x + 25, eye_center_y - 35))

class AngryExpression(BaseExpression):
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
        
        eyebrow_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE), pygame.SRCALPHA)
        for i, (eye_x, is_left) in enumerate([(left_x, True), (right_x, False)]):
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
        
        for eye_x in [left_x, right_x]:
            squint_scale = 0.35 
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 1.2), 0.5)
            
            eye_surface = pygame.Surface((EYE_RADIUS * 2 + 4, EYE_RADIUS * 2 + 4), pygame.SRCALPHA)
            self._draw_radial_gradient_eye(eye_surface, EYE_RADIUS + 2, EYE_RADIUS + 2, EYE_RADIUS)
            
            squinted = pygame.transform.scale(eye_surface, 
                                            (EYE_RADIUS * 2, int(EYE_RADIUS * 2 * squint_scale)))
            screen.blit(squinted, (eye_x - EYE_RADIUS - 2, 
                                  eye_center_y - int(EYE_RADIUS * squint_scale) + int(shake_offset)))
            
            self._draw_gradient_pupil(screen, eye_x, 
                                     eye_center_y + int(shake_offset), 
                                     PUPIL_RADIUS, squint_scale * 0.8)

class ConfusedExpression(BaseExpression):
    def __init__(self):
        super().__init__("confused")
        self.question_alpha = 0
        self.blink_timer = 0
        self.left_blinking = False
        
    def update(self, dt: float):
        self.question_alpha = int(128 + 80 * math.sin(pygame.time.get_ticks() / 500))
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
        
        left_scale = 0.3 if self.left_blinking else 1.0
        self._draw_eye_glow(screen, left_x, eye_center_y, int(EYE_RADIUS * 1.3))
        self._draw_radial_gradient_eye(screen, left_x, eye_center_y, EYE_RADIUS, left_scale)
        if left_scale > 0.3:
            self._draw_gradient_pupil(screen, left_x, eye_center_y, PUPIL_RADIUS, left_scale)
        
        right_offset_y = -8
        self._draw_eye_glow(screen, right_x, eye_center_y + right_offset_y, int(EYE_RADIUS * 1.3))
        self._draw_radial_gradient_eye(screen, right_x, eye_center_y + right_offset_y, EYE_RADIUS)
        self._draw_gradient_pupil(screen, right_x, eye_center_y + right_offset_y, int(PUPIL_RADIUS * 0.9))
        
        font = pygame.font.SysFont(None, 80)
        question = font.render("?", True, (200, 200, 255))
        question.set_alpha(self.question_alpha)
        screen.blit(question, (center_x - 15, eye_center_y - EYE_RADIUS - 60))

class SleepExpression(BaseExpression):
    def __init__(self):
        super().__init__("sleep")
        self.zzz_particles = []
        self.breath = 0
        
    def update(self, dt: float):
        self.breath += dt * 2
        if random.random() < 0.03:
            self.zzz_particles.append({
                'x': SCREEN_SIZE // 2 + random.randint(-30, 30),
                'y': SCREEN_SIZE // 2,
                'size': 20,
                'alpha': 255,
                'offset': random.random() * math.pi * 2
            })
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
        breath_offset = math.sin(self.breath) * 3
        
        for eye_x in [left_x, right_x]:
            y = eye_center_y + int(breath_offset)
            arc_surface = pygame.Surface((EYE_RADIUS * 3, EYE_RADIUS * 2), pygame.SRCALPHA)
            arc_color = (180, 200, 230)
            for angle in range(-70, 71, 4):
                rad = math.radians(angle + 90)
                r = EYE_RADIUS * 0.85
                dot_x = int(EYE_RADIUS * 1.5 + r * math.cos(rad))
                dot_y = int(EYE_RADIUS * 0.5 - r * math.sin(rad) * 0.25)
                pygame.draw.circle(arc_surface, arc_color, (dot_x, dot_y), 5)
            screen.blit(arc_surface, (eye_x - EYE_RADIUS * 1.5, y - EYE_RADIUS))
        
        font = pygame.font.SysFont(None, 40)
        for p in self.zzz_particles:
            z_text = font.render("Z", True, (200, 220, 255))
            z_text.set_alpha(int(p['alpha']))
            scaled = pygame.transform.scale(z_text, (p['size'], p['size']))
            screen.blit(scaled, (int(p['x'] - p['size']//2), int(p['y'])))

class LoadingExpression(BaseExpression):
    def __init__(self):
        super().__init__("loading")
        self.angle = 0
        
    def update(self, dt: float):
        self.angle += dt * 180 
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        for i, eye_x in enumerate([left_x, right_x]):
            offset_angle = i * 180 
            for j in range(8):
                angle_rad = math.radians(self.angle + offset_angle + j * 45)
                r = EYE_RADIUS * 0.7
                dot_x = eye_x + r * math.cos(angle_rad)
                dot_y = eye_center_y + r * math.sin(angle_rad)
                alpha = int(100 + 155 * (j / 7))
                color = (100 + j * 10, 150 + j * 10, 255, alpha)
                size = int(6 + 4 * (j / 7))
                pygame.draw.circle(screen, color, (int(dot_x), int(dot_y)), size)
            pygame.draw.circle(screen, (150, 200, 255), (eye_x, eye_center_y), 8)

class ListeningExpression(BaseExpression):
    def __init__(self):
        super().__init__("listening")
        self.waves = []
        self.last_wave_time = 0
        
    def update(self, dt: float):
        current_time = pygame.time.get_ticks() / 1000.0
        if current_time - self.last_wave_time > 0.5:
            self.waves.append({'radius': 10, 'alpha': 255})
            self.last_wave_time = current_time
        for wave in self.waves[:]:
            wave['radius'] += dt * 60
            wave['alpha'] -= dt * 200
            if wave['alpha'] <= 0:
                self.waves.remove(wave)
    
    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        eye_center_y = center_y + EYE_Y_OFFSET
        left_x = center_x - EYE_DISTANCE // 2
        right_x = center_x + EYE_DISTANCE // 2
        
        for eye_x in [left_x, right_x]:
            self._draw_eye_glow(screen, eye_x, eye_center_y, int(EYE_RADIUS * 2), 1.2)
            self._draw_radial_gradient_eye(screen, eye_x, eye_center_y, EYE_RADIUS)
            self._draw_gradient_pupil(screen, eye_x, eye_center_y, PUPIL_RADIUS, 1.0, 1.0, True)
        
        for wave in self.waves:
            for eye_x in [left_x, right_x]:
                wave_surface = pygame.Surface((wave['radius'] * 2, wave['radius'] * 2), pygame.SRCALPHA)
                alpha = max(0, min(255, int(wave['alpha'])))
                color = (100, 180, 255, alpha // 3)
                pygame.draw.circle(wave_surface, color, (wave['radius'], wave['radius']), wave['radius'], 3)
                screen.blit(wave_surface, (eye_x - wave['radius'], eye_center_y - wave['radius']))
        
        if self.waves:
            wave = self.waves[-1]
            mid_x = (left_x + right_x) // 2
            wave_surf = pygame.Surface((wave['radius'] * 2, wave['radius'] * 2), pygame.SRCALPHA)
            alpha = max(0, min(255, int(wave['alpha'])))
            color = (150, 200, 255, alpha // 4)
            pygame.draw.circle(wave_surf, color, (wave['radius'], wave['radius']), wave['radius'], 2)
            screen.blit(wave_surf, (mid_x - wave['radius'], eye_center_y - wave['radius'] + 50))

class ExpressionManager:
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
            ExpressionType.SEEK: SeekExpression(),
        }
        self.current_expression = self.expressions[ExpressionType.IDLE]
        self.transition = TransitionState()
        self.screen = None
        self.mask_surface = None

        # 👇 新增：缓存扫描线，不用每帧重新创建
        self._scan_surface = pygame.Surface((SCREEN_SIZE, 2), pygame.SRCALPHA)
        self._scan_surface.fill((100, 180, 255, 10))

        self._create_mask()

    def _create_mask(self):
        # 👇 终极性能优化：抛弃 SRCALPHA，改用 ColorKey (绿幕抠像原理)
        # 不再逐像素计算透明度，极大降低 CPU 负载
        self.mask_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE))
        TRANSPARENT_COLOR = (255, 0, 255)  # 定义一个绝对不会用到的“死亡芭比粉”

        # 1. 先用背景色涂满整个遮罩
        self.mask_surface.fill(BG_COLOR)
        # 2. 在中间挖一个“死亡芭比粉”的圆
        pygame.draw.circle(self.mask_surface, TRANSPARENT_COLOR,
                           (SCREEN_SIZE // 2, SCREEN_SIZE // 2),
                           SCREEN_SIZE // 2 - 2)
        # 3. 告诉 Pygame，把“死亡芭比粉”当成全透明
        self.mask_surface.set_colorkey(TRANSPARENT_COLOR)

    def set_expression(self, expr_type: ExpressionType, transition_duration: float = 0.3):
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
            self.expressions[expr_type].reset()
        return True

    def set_expression_by_name(self, name: str, transition_duration: float = 0.3) -> bool:
        try:
            expr_type = ExpressionType(name.lower())
            return self.set_expression(expr_type, transition_duration)
        except ValueError:
            return False

    def update(self, dt: float):
        if self.transition.is_transitioning:
            self.transition.progress += dt / self.transition.duration
            if self.transition.progress >= 1.0:
                self.transition.progress = 1.0
                self.transition.is_transitioning = False
                if self.transition.to_expression:
                    self.current_expression = self.expressions[self.transition.to_expression]
        self.current_expression.update(dt)

    def draw(self, screen: pygame.Surface):
        self.screen = screen
        center_x = SCREEN_SIZE // 2
        center_y = SCREEN_SIZE // 2

        screen.fill(BG_COLOR)
        self.current_expression.draw(screen, center_x, center_y)

        if self.transition.is_transitioning and self.transition.from_expression:
            from_expr = self.expressions[self.transition.from_expression]
            trans_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE), pygame.SRCALPHA)
            from_expr.draw(trans_surface, center_x, center_y)
            fade_alpha = int(255 * (1.0 - self.transition.progress))
            trans_surface.set_alpha(fade_alpha)
            screen.blit(trans_surface, (0, 0))

        self._draw_tech_details(screen)
        # 此时 blit 这个 mask，性能消耗几乎为 0！
        screen.blit(self.mask_surface, (0, 0))

    def _draw_tech_details(self, screen: pygame.Surface):
        # 👇 使用上面 __init__ 里缓存好的扫描线
        line_y = (pygame.time.get_ticks() // 20) % SCREEN_SIZE
        screen.blit(self._scan_surface, (0, line_y))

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
        return self.current_expression.name

__all__ = [
    'ExpressionType', 'ExpressionManager', 'BaseExpression', 'IdleExpression',
    'HappyExpression', 'SadExpression', 'SurprisedExpression', 'AngryExpression',
    'ConfusedExpression', 'SleepExpression', 'LoadingExpression', 'ListeningExpression',
    'SCREEN_SIZE', 'FPS', 'BG_COLOR',
]
