"""WorkMate 4 轴臂正运动学（numpy 版，与 rl/workmate_arm/kinematics.py 同一套数学）。"""

from __future__ import annotations

import numpy as np

_CHAIN = (
    ((0.0, 0.0, 0.0521), "z"),
    ((-0.008, 0.0, 0.0456), "y"),
    ((-0.066, 0.0, 0.165), "y"),
    ((-0.128, 0.0, 0.020), "y"),
)


def _rot(angle: float, axis: str) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    if axis == "z":
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def forward_kinematics(q) -> np.ndarray:
    """q: (4,) 关节角 [rad] -> link4 原点在 base 系下的位置 [m]。"""
    q = np.asarray(q, dtype=np.float64)
    rot = np.eye(3)
    pos = np.zeros(3)
    for i, (offset, axis) in enumerate(_CHAIN):
        pos = pos + rot @ np.asarray(offset)
        rot = rot @ _rot(q[i], axis)
    return pos.astype(np.float32)
