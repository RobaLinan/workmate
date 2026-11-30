"""WorkMate 4 轴臂高度保持环境：末端稳定在竖直线上的指定高度。"""

from __future__ import annotations

import torch

from isaaclab.utils import configclass
from isaaclab.utils.math import sample_uniform

from .reach_env import WorkmateReachEnv, WorkmateReachEnvCfg


@configclass
class WorkmateHeightEnvCfg(WorkmateReachEnvCfg):
    # 目标：前侧竖直线 x=+0.18, y=0，高度每局随机（对应 /target_altitude 0-0.19m）
    line_x = 0.18
    height_range = (0.10, 0.29)
    hold_dist = 0.01
    rew_hold = 0.5
    rew_success = 0.0
    rew_action_rate = -0.5
    rew_joint_vel = -0.01
    # 前侧折叠支路：动作中心/范围由几何分析确定（q4=-(q2+q3) 覆盖 -0.6..-2.9）
    joint_action_offset = (0.0, 2.1, -0.35, -1.8)
    joint_action_limit = (0.3, 0.65, 0.65, 1.2)
    reset_q23_max = 2.9


class WorkmateHeightEnv(WorkmateReachEnv):
    cfg: WorkmateHeightEnvCfg

    def _sample_targets(self, n: int, ee0: torch.Tensor) -> torch.Tensor:
        h = sample_uniform(*self.cfg.height_range, (n,), self.device)
        target = torch.stack(
            (torch.full_like(h, self.cfg.line_x), torch.zeros_like(h), h),
            dim=-1,
        )
        for _ in range(10):
            bad = torch.norm(target - ee0, dim=-1) < 0.05
            if not bad.any():
                break
            m = int(bad.sum())
            h = sample_uniform(*self.cfg.height_range, (m,), self.device)
            target[bad] = torch.stack(
                (torch.full_like(h, self.cfg.line_x), torch.zeros_like(h), h),
                dim=-1,
            )
        return target

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        self._dist = torch.norm(self._ee_pos_local() - self._target_pos, dim=-1)
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return torch.zeros_like(time_out), time_out

    def _get_rewards(self) -> torch.Tensor:
        dist = self._dist
        q = self._joint_pos()
        qd = self.robot.data.joint_vel[:, self._joint_ids]
        pitch = q[:, 1] + q[:, 2] + q[:, 3]
        action_rate = torch.sum((self._actions - self._prev_actions) ** 2, dim=-1)
        self._prev_actions = self._actions.clone()
        return (
            -dist
            + self.cfg.rew_hold * (dist < self.cfg.hold_dist)
            + self.cfg.rew_action_rate * action_rate
            + self.cfg.rew_head_level * pitch**2
            + self.cfg.rew_joint_vel * torch.sum(qd**2, dim=-1)
        )
