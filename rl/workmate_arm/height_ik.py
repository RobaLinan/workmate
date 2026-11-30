"""height.py 的安全工作区逆解（与真机控制器同一套公式）。

alt ∈ [0, 0.19] -> 关节角 [q1..q4]（URDF/真机帧）。
已验证：alt=0 时输出 [0, 1.330, -1.858, 1.317]，与真机实测姿态一致。
"""

from __future__ import annotations

import math

import torch

L1 = 0.169
L2 = 0.127
X = 0.15
MIN_X = 0.08
R_MAX = L1 + L2 - 0.002
J4_OFFSET = 0.3


def ik_height(alt: torch.Tensor) -> torch.Tensor:
    """alt: (N,) -> q: (N,4)，全部在 height.py 验证过的安全构型上。"""
    y = -0.1 - alt
    x = torch.full_like(y, X)
    r = torch.sqrt(x * x + y * y)
    over = r > R_MAX
    x_far = torch.sqrt(torch.clamp(R_MAX * R_MAX - y * y, min=0.0))
    x = torch.where(over, x_far, x)
    x = torch.clamp(x, min=MIN_X)
    r2 = torch.sqrt(x * x + y * y)
    over2 = r2 > R_MAX
    y_far = torch.sign(y) * torch.sqrt(torch.clamp(R_MAX * R_MAX - x * x, min=0.0))
    y = torch.where(over2, y_far, y)

    c = torch.clamp((x * x + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -1.0, 1.0)
    t3 = torch.acos(c)
    t2 = torch.atan2(y, x) - torch.atan2(L2 * torch.sin(t3), L1 + L2 * torch.cos(t3))
    j2 = -t2
    j3 = -t3
    j4 = j2 - j3 - math.pi / 2.0 - J4_OFFSET
    return torch.stack((torch.zeros_like(j2), j2, j3, j4), dim=-1)


def ik_height_np(alt: float) -> list[float]:
    t = ik_height(torch.tensor([alt], dtype=torch.float64))
    return [float(v) for v in t[0]]
