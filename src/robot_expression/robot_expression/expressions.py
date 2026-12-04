#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情系统 - 表情绘制模块（简单可爱扁平风）

暖米色圆脸 + 深棕大眼睛 + 粉腮红；无渐变、无扫描线，纯扁平形状。
对外接口与原版一致：ExpressionType / ExpressionManager / SCREEN_SIZE / FPS / BG_COLOR。
所有动画基于内部累计时间 self.t（不依赖 pygame.time.get_ticks），便于离线渲染预览。
"""

import math
import random
from dataclasses import dataclass
from typing import Optional
from enum import Enum

import pygame

# ==================== 配置参数 ====================
SCREEN_SIZE = 480
FPS = 30

# 配色（暖色、低饱和）
BG_COLOR = (12, 11, 10)        # 圆外角落，与机身黑边融合
FACE_COLOR = (255, 246, 230)   # 暖米色脸
INK = (67, 51, 44)             # 深棕主笔画
INK_SOFT = (158, 132, 118)     # 次要笔画
BLUSH = (255, 148, 158)        # 腮红
PINK = (255, 122, 140)
BLUE = (122, 176, 235)         # 眼泪
YELLOW = (255, 214, 120)       # 星星

# 布局
CX = SCREEN_SIZE // 2
CY = SCREEN_SIZE // 2
FACE_R = SCREEN_SIZE // 2 - 2
EYE_DX = 85                    # 双眼中心相对屏幕中线偏移
EYE_Y = 212                    # 眼中心 y
EYE_W = 104
EYE_H = 124
MOUTH_Y = 336
BLUSH_X = 122
BLUSH_Y = 300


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
    SPEAKING = "speaking"


@dataclass
class TransitionState:
    from_expression: Optional[ExpressionType] = None
    to_expression: ExpressionType = ExpressionType.IDLE
    progress: float = 1.0
    duration: float = 0.3
    is_transitioning: bool = False


class BaseExpression:
    """表情基类：扁平绘制工具 + 累计时钟"""

    _surface_cache = {}
    _fonts = {}

    def __init__(self, name: str):
        self.name = name
        self.t = 0.0

    def reset(self):
        self.t = 0.0

    def update(self, dt: float):
        self.t += dt

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        pass

    # ---------- 基础绘制 ----------

    def _face(self, screen: pygame.Surface):
        screen.fill(BG_COLOR)
        pygame.draw.circle(screen, FACE_COLOR, (CX, CY), FACE_R)

    def _line(self, screen, color, p0, p1, width):
        pygame.draw.line(screen, color, p0, p1, width)
        r = max(1, width // 2)
        pygame.draw.circle(screen, color, p0, r)
        pygame.draw.circle(screen, color, p1, r)

    def _arc(self, screen, color, cx, cy, rx, ry, a0, a1, width):
        """圆头粗弧线：沿椭圆角度铺圆点，端点自然圆角"""
        steps = max(10, int(abs(a1 - a0) / 4))
        r = max(2, width // 2)
        for i in range(steps + 1):
            ang = math.radians(a0 + (a1 - a0) * i / steps)
            x = int(cx + rx * math.cos(ang))
            y = int(cy + ry * math.sin(ang))
            pygame.draw.circle(screen, color, (x, y), r)

    def _eye_open(self, screen, ex, ey, w=EYE_W, h=EYE_H, look=(0.0, 0.0), blink=0.0, shine=1.0):
        if blink > 0.86:
            self._line(screen, INK, (int(ex - w / 2 + 6), int(ey)),
                       (int(ex + w / 2 - 6), int(ey)), 14)
            return
        hh = max(12, int(h * (1.0 - 0.9 * blink)))
        rect = pygame.Rect(0, 0, w, hh)
        rect.center = (int(ex), int(ey))
        pygame.draw.ellipse(screen, INK, rect)
        hx = ex - w * 0.17 + look[0]
        hy = ey - hh * 0.22 + look[1]
        pygame.draw.circle(screen, (255, 255, 255),
                           (int(hx), int(hy)), max(6, int(w * 0.13 * shine)))
        pygame.draw.circle(screen, (255, 255, 255),
                           (int(ex + w * 0.20 + look[0] * 0.7),
                            int(ey + hh * 0.22 + look[1] * 0.7)),
                           max(3, int(w * 0.055 * shine)))

    def _mouth_smile(self, screen, w=36, depth=9, width=10, y=MOUTH_Y):
        self._arc(screen, INK, CX, y - depth, w // 2, depth, 20, 160, width)

    def _mouth_frown(self, screen, w=30, depth=8, width=10, y=MOUTH_Y):
        self._arc(screen, INK, CX, y + depth, w // 2, depth, 200, 340, width)

    def _mouth_flat(self, screen, y=MOUTH_Y, w=24):
        self._line(screen, INK, (CX - w // 2, y), (CX + w // 2, y), 9)

    def _blush_stamp(self, alpha):
        key = ("blush", int(alpha))
        surf = self._surface_cache.get(key)
        if surf is None:
            surf = pygame.Surface((80, 40), pygame.SRCALPHA)
            pygame.draw.ellipse(surf, (*BLUSH, int(alpha)), pygame.Rect(0, 0, 80, 40))
            self._surface_cache[key] = surf
        return surf

    def _blush_pair(self, screen, alpha=90):
        s = self._blush_stamp(alpha)
        screen.blit(s, (CX - BLUSH_X - 40, BLUSH_Y - 20))
        screen.blit(s, (CX + BLUSH_X - 40, BLUSH_Y - 20))

    def _sparkle(self, screen, x, y, size, alpha):
        s = int(size)
        surf = pygame.Surface((s * 2 + 2, s * 2 + 2), pygame.SRCALPHA)
        c = s + 1
        pts = []
        for k in range(8):
            ang = math.pi / 2 + k * math.pi / 4
            r = s if k % 2 == 0 else s * 0.32
            pts.append((c + r * math.cos(ang), c + r * math.sin(ang)))
        pygame.draw.polygon(surf, (*YELLOW, max(0, min(255, int(alpha)))), pts)
        screen.blit(surf, (int(x - c), int(y - c)))

    def _font(self, size):
        if size not in BaseExpression._fonts:
            BaseExpression._fonts[size] = pygame.font.SysFont(None, size)
        return BaseExpression._fonts[size]

    def _glyph(self, screen, ch, x, y, size, color, alpha=255):
        text = self._font(size).render(ch, True, color)
        text.set_alpha(alpha)
        screen.blit(text, (int(x), int(y)))


class IdleExpression(BaseExpression):
    """待机：呼吸浮动 + 随机眨眼 + 眼神游移"""

    def __init__(self):
        super().__init__("idle")
        self._reset_timers()

    def _reset_timers(self):
        self.next_blink = random.uniform(1.8, 4.5)
        self.blink_t = -1.0
        self.blink_dur = 0.18
        self.next_gaze = random.uniform(1.2, 3.0)
        self.gaze = (0.0, 0.0)
        self.gaze_target = (0.0, 0.0)

    def reset(self):
        super().reset()
        self._reset_timers()

    def update(self, dt: float):
        super().update(dt)
        if self.blink_t < 0 and self.t >= self.next_blink:
            self.blink_t = 0.0
            self.blink_dur = random.uniform(0.14, 0.24)
        if self.blink_t >= 0:
            self.blink_t += dt
            if self.blink_t >= self.blink_dur:
                self.blink_t = -1.0
                self.next_blink = self.t + random.uniform(1.8, 4.5)
        self._update_gaze(dt)

    def _update_gaze(self, dt: float):
        if self.t >= self.next_gaze:
            self.gaze_target = (random.uniform(-12, 12), random.uniform(-8, 8))
            self.next_gaze = self.t + random.uniform(1.2, 3.2)
        self._smooth_gaze(dt)

    def _smooth_gaze(self, dt: float, k=8.0):
        f = min(1.0, dt * k)
        self.gaze = (self.gaze[0] + (self.gaze_target[0] - self.gaze[0]) * f,
                     self.gaze[1] + (self.gaze_target[1] - self.gaze[1]) * f)

    def _blink_value(self):
        if self.blink_t < 0:
            return 0.0
        p = min(1.0, self.blink_t / self.blink_dur)
        return math.sin(p * math.pi)

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        bob = math.sin(self.t * 1.6) * 2.0
        blink = self._blink_value()
        self._blush_pair(screen, 70)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex, EYE_Y + bob, look=self.gaze, blink=blink)
        self._mouth_smile(screen, w=36, depth=9, width=10, y=MOUTH_Y + bob)


class SeekExpression(IdleExpression):
    """找猫/巡视：左右缓慢扫视"""

    def __init__(self):
        super().__init__()
        self.name = "seek"

    def _update_gaze(self, dt: float):
        self.gaze_target = (math.sin(self.t * 1.4) * 28.0,
                            math.sin(self.t * 0.9) * 4.0)
        self._smooth_gaze(dt, k=5.0)

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        super().draw(screen, center_x, center_y)


class HappyExpression(BaseExpression):
    """开心：^^ 弯眼 + 弹跳 + 星星"""

    def __init__(self):
        super().__init__("happy")

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        bob = math.sin(self.t * 5.0) * 6.0
        self._blush_pair(screen, 150)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._arc(screen, INK, ex, EYE_Y + 14 + bob, 50, 30, 200, 340, 16)
        self._mouth_smile(screen, w=56, depth=20, width=13, y=MOUTH_Y + bob)
        for sx, sy, ph in ((CX - 128, 96, 0.0), (CX + 136, 84, 1.3)):
            alpha = 150 + 90 * math.sin(self.t * 4.0 + ph)
            self._sparkle(screen, sx, sy, 15, alpha)


class SadExpression(BaseExpression):
    """难过：垂眼 + 泪滴 + 小撇嘴"""

    def __init__(self):
        super().__init__("sad")

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        droop = 6
        self._blush_pair(screen, 50)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex, EYE_Y + droop, look=(-3, 7))
        self._mouth_frown(screen, w=30, depth=8, width=10, y=MOUTH_Y + 6)

        p = (self.t % 2.2) / 2.2
        alpha = 255 if p < 0.7 else int(255 * (1 - (p - 0.7) / 0.3))
        ty = EYE_Y + 74 + int(60 * p)
        tear = pygame.Surface((18, 26), pygame.SRCALPHA)
        pygame.draw.ellipse(tear, (*BLUE, max(0, alpha)), pygame.Rect(0, 6, 18, 19))
        pygame.draw.polygon(tear, (*BLUE, max(0, alpha)),
                            [(9, 0), (0, 12), (18, 12)])
        pygame.draw.circle(tear, (255, 255, 255, max(0, alpha)), (6, 13), 3)
        screen.blit(tear, (CX + EYE_DX + 4, ty))


class SurprisedExpression(BaseExpression):
    """惊讶：瞪大眼睛 + O 型嘴"""

    def __init__(self):
        super().__init__("surprised")

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        pop = 1.0 + 0.02 * math.sin(self.t * 8.0)
        self._blush_pair(screen, 60)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex, EYE_Y - 6,
                           w=int(114 * pop), h=int(138 * pop), shine=0.8)
        o = pygame.Rect(0, 0, 34, 44)
        o.center = (CX, MOUTH_Y + 8)
        pygame.draw.ellipse(screen, INK, o)
        for sx in (CX - 152, CX + 136):
            self._line(screen, INK_SOFT, (sx, 104), (sx, 138), 10)
            pygame.draw.circle(screen, INK_SOFT, (sx, 158), 6)


class AngryExpression(BaseExpression):
    """生气：竖眉毛 + 眯眼 + 气鼓鼓"""

    def __init__(self):
        super().__init__("angry")

    def _puff(self, screen, x, base_y, phase):
        p = ((self.t + phase) % 1.4) / 1.4
        alpha = int(170 * (1 - p))
        r1 = int(8 + 6 * p)
        half = r1 + 10
        surf = pygame.Surface((half * 2, half * 2), pygame.SRCALPHA)
        col = (*INK_SOFT, max(0, alpha))
        pygame.draw.circle(surf, col, (half, half), r1)
        pygame.draw.circle(surf, col, (half - r1 // 2 - 2, half + 3), max(3, int(r1 * 0.6)))
        pygame.draw.circle(surf, col, (half + r1 // 2 + 2, half + 3), max(3, int(r1 * 0.6)))
        screen.blit(surf, (int(x - half), int(base_y - p * 40 - half)))

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        shake = math.sin(self.t * 32.0) * 2.0
        self._line(screen, INK, (int(CX - 150 + shake), EYE_Y - 92),
                   (int(CX - 52 + shake), EYE_Y - 62), 16)
        self._line(screen, INK, (int(CX + 150 + shake), EYE_Y - 92),
                   (int(CX + 52 + shake), EYE_Y - 62), 16)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex + shake, EYE_Y + 8, w=104, h=52)
        self._mouth_frown(screen, w=26, depth=6, width=10, y=MOUTH_Y + 2)
        self._puff(screen, CX - 176, 102, 0.0)
        self._puff(screen, CX + 176, 92, 0.7)


class ConfusedExpression(BaseExpression):
    """困惑：歪头 + 单眼眨 + 问号"""

    def __init__(self):
        super().__init__("confused")

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        self._blush_pair(screen, 60)
        self._eye_open(screen, CX - EYE_DX, EYE_Y, look=(9, -6))
        self._arc(screen, INK, CX + EYE_DX, EYE_Y + 14, 48, 28, 200, 340, 15)
        self._line(screen, INK, (CX - 16, MOUTH_Y + 2), (CX + 16, MOUTH_Y - 4), 9)
        qy = 84 + math.sin(self.t * 2.4) * 6
        alpha = 190 + 60 * math.sin(self.t * 3.2)
        self._glyph(screen, "?", CX + 96, qy, 88, INK_SOFT, max(0, min(255, int(alpha))))


class SleepExpression(BaseExpression):
    """睡觉：闭眼 + 呼吸 + 漂浮 Z"""

    def __init__(self):
        super().__init__("sleep")
        self.zs = []
        self.next_z = 0.6

    def update(self, dt: float):
        super().update(dt)
        if self.t >= self.next_z:
            self.zs.append({"x": CX + 118 + random.uniform(-8, 8),
                            "y": 152, "age": 0.0,
                            "size": random.uniform(0.85, 1.15)})
            self.next_z = self.t + random.uniform(0.8, 1.3)
        for z in self.zs:
            z["age"] += dt
        self.zs = [z for z in self.zs if z["age"] < 2.4]

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        breath = math.sin(self.t * 1.2) * 3.0
        self._blush_pair(screen, 85)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._arc(screen, INK, ex, EYE_Y + 14 + breath, 48, 26, 200, 340, 14)
        self._mouth_flat(screen, y=MOUTH_Y + 6 + breath, w=22)
        for z in self.zs:
            p = z["age"] / 2.4
            x = z["x"] + p * 46
            y = z["y"] - p * 96
            alpha = int(255 * (1 - p * p))
            size = int(58 * z["size"] * (0.75 + 0.45 * p))
            if size >= 12:
                self._glyph(screen, "Z", x, y, size, INK_SOFT, alpha)


class LoadingExpression(BaseExpression):
    """加载：豆豆眼 + 三颗弹跳小球"""

    def __init__(self):
        super().__init__("loading")

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        self._blush_pair(screen, 60)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            pygame.draw.circle(screen, INK, (ex, EYE_Y), 17)
            pygame.draw.circle(screen, (255, 255, 255), (ex - 6, EYE_Y - 6), 5)
        for i in range(3):
            phase = self.t * 5.0 - i * 0.9
            dy = -abs(math.sin(phase)) * 16
            x = CX + (i - 1) * 50
            pygame.draw.circle(screen, INK_SOFT, (x, int(MOUTH_Y + 14 + dy)), 11)


class ListeningExpression(IdleExpression):
    """聆听：眼睛亮亮的 + 音符漂浮"""

    def __init__(self):
        super().__init__()
        self.name = "listening"

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        bob = math.sin(self.t * 1.6) * 2.0
        blink = self._blink_value()
        self._blush_pair(screen, 120)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex, EYE_Y + bob, look=(0, -2),
                           blink=blink, shine=1.15)
        self._mouth_smile(screen, w=34, depth=8, width=9, y=MOUTH_Y + bob)
        ny = 122 + math.sin(self.t * 2.2) * 8
        nx = CX + 120
        pygame.draw.ellipse(screen, INK_SOFT,
                            pygame.Rect(int(nx), int(ny + 30), 20, 15))
        self._line(screen, INK_SOFT, (int(nx + 18), int(ny + 37)),
                   (int(nx + 18), int(ny - 2)), 5)
        pygame.draw.polygon(screen, INK_SOFT, [
            (int(nx + 18), int(ny - 2)),
            (int(nx + 34), int(ny + 10)),
            (int(nx + 18), int(ny + 8)),
        ])


class SpeakingExpression(IdleExpression):
    """说话：嘴巴一开一合（TTS 播放期间）"""

    def __init__(self):
        super().__init__()
        self.name = "speaking"

    def draw(self, screen: pygame.Surface, center_x: int, center_y: int):
        self._face(screen)
        bob = math.sin(self.t * 1.6) * 1.5
        blink = self._blink_value()
        self._blush_pair(screen, 120)
        for ex in (CX - EYE_DX, CX + EYE_DX):
            self._eye_open(screen, ex, EYE_Y + bob, look=self.gaze, blink=blink, shine=1.1)
        # 快开合 + 慢包络，读起来像说话而不是机械开合
        openness = 0.5 + 0.5 * math.sin(self.t * 12.0 + math.sin(self.t * 3.1) * 2.0)
        mouth = pygame.Rect(0, 0, 32, int(8 + 22 * openness))
        mouth.center = (CX, MOUTH_Y + 4 + int(bob))
        pygame.draw.ellipse(screen, INK, mouth)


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
            ExpressionType.SPEAKING: SpeakingExpression(),
        }
        self.current_expression = self.expressions[ExpressionType.IDLE]
        self.transition = TransitionState()
        self.screen = None
        self.mask_surface = None
        self._create_mask()

    def _create_mask(self):
        # 圆外涂黑 + circle 抠洞（colorkey 方式，零逐像素开销）
        self.mask_surface = pygame.Surface((SCREEN_SIZE, SCREEN_SIZE))
        TRANSPARENT_COLOR = (255, 0, 255)
        self.mask_surface.fill(BG_COLOR)
        pygame.draw.circle(self.mask_surface, TRANSPARENT_COLOR,
                           (SCREEN_SIZE // 2, SCREEN_SIZE // 2),
                           FACE_R)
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
            self.transition.duration = max(1e-4, transition_duration)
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

        screen.blit(self.mask_surface, (0, 0))

    def get_current_expression_name(self) -> str:
        return self.current_expression.name


__all__ = [
    'ExpressionType', 'ExpressionManager', 'BaseExpression', 'IdleExpression',
    'HappyExpression', 'SadExpression', 'SurprisedExpression', 'AngryExpression',
    'ConfusedExpression', 'SleepExpression', 'LoadingExpression', 'ListeningExpression',
    'SpeakingExpression', 'SCREEN_SIZE', 'FPS', 'BG_COLOR',
]
