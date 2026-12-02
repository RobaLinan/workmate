"""WorkMate 4 轴臂在 base 坐标系下的正运动学（末端 = link4 原点）。"""

from __future__ import annotations

import torch

# URDF: 每个关节 = 相对父关节的平移，再绕轴旋转。joint1 绕 z，其余绕 y。
_CHAIN = (
    ((0.0, 0.0, 0.0521), "z"),
    ((-0.008, 0.0, 0.0456), "y"),
    ((-0.066, 0.0, 0.165), "y"),
    ((-0.128, 0.0, 0.020), "y"),
)


def _rot(angle: torch.Tensor, axis: str) -> torch.Tensor:
    c, s = torch.cos(angle), torch.sin(angle)
    zero, one = torch.zeros_like(c), torch.ones_like(c)
    if axis == "z":
        return torch.stack(
            (torch.stack((c, -s, zero), -1), torch.stack((s, c, zero), -1), torch.stack((zero, zero, one), -1)),
            dim=-2,
        )
    return torch.stack(
        (torch.stack((c, zero, s), -1), torch.stack((zero, one, zero), -1), torch.stack((-s, zero, c), -1)),
        dim=-2,
    )


def forward_kinematics(q: torch.Tensor) -> torch.Tensor:
    """q: (N, 4) 关节角 [rad] -> (N, 3) link4 原点在 base 系下的位置 [m]。"""
    n = q.shape[0]
    rot = torch.eye(3, device=q.device, dtype=q.dtype).expand(n, 3, 3)
    pos = torch.zeros(n, 3, device=q.device, dtype=q.dtype)
    for i, (offset, axis) in enumerate(_CHAIN):
        offset_t = torch.tensor(offset, device=q.device, dtype=q.dtype)
        pos = pos + torch.einsum("nij,j->ni", rot, offset_t)
        rot = rot @ _rot(q[:, i], axis)
    return pos

def forward_kinematics_pose(q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    """q: (N, 4) 关节角 [rad] -> (pos (N, 3), rot (N, 3, 3))，link4 原点位置与姿态矩阵。"""
    n = q.shape[0]
    rot = torch.eye(3, device=q.device, dtype=q.dtype).expand(n, 3, 3)
    pos = torch.zeros(n, 3, device=q.device, dtype=q.dtype)
    for i, (offset, axis) in enumerate(_CHAIN):
        offset_t = torch.tensor(offset, device=q.device, dtype=q.dtype)
        pos = pos + torch.einsum("nij,j->ni", rot, offset_t)
        rot = rot @ _rot(q[:, i], axis)
    return pos, rot
