"""WorkMate 4 轴臂高度保持环境：末端稳定在竖直线上的指定高度。"""

from __future__ import annotations

import torch

from isaaclab.utils import configclass
from isaaclab.utils.math import sample_uniform

from .height_ik import ik_height
from .kinematics import forward_kinematics
from .reach_env import WorkmateReachEnv, WorkmateReachEnvCfg


@configclass
class WorkmateHeightEnvCfg(WorkmateReachEnvCfg):
    # 目标：前侧竖直线 x=+0.18, y=0，高度每局随机（对应 /target_altitude 0-0.19m）
    line_x = 0.18  # use_height_ik=True 时不再使用
    use_height_ik = True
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
    action_lag_alpha_range = (0.4, 0.8)  # 舵机响应滞后随机化（tau ≈ 0.05-0.22s）
    rew_head_level = 0.0  # 安全姿态本身低头，不再要求水平
    rew_joint_track = -2.0  # IK 关节目标奖励（use_height_ik 时替代距离奖励）
    fixed_height = None  # 诊断用：设为 float 则目标高度固定


class WorkmateHeightEnv(WorkmateReachEnv):
    cfg: WorkmateHeightEnvCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        if cfg.use_height_ik:
            alts = torch.linspace(0.0, 0.19, 39, device=self.device)
            q = ik_height(alts)
            lo, hi = q.min(dim=0).values, q.max(dim=0).values
            half = 0.5 * (hi - lo) + 0.05
            self._limit_half = half
            self._limit_mid = 0.5 * (lo + hi)
            print(f"[height_ik] action offset={[round(float(v),3) for v in self._limit_mid]} "
                  f"limit={[round(float(v),3) for v in self._limit_half]}")

    def _ik_configs(self, n: int) -> torch.Tensor:
        alt = sample_uniform(0.0, 0.19, (n,), self.device)
        q = ik_height(alt)
        return q + sample_uniform(-0.01, 0.01, (n, 4), self.device)

    def _sample_level_configs(self, n: int) -> torch.Tensor:
        """安全曲线重置：q 从 height.py 验证过的构型中采样。"""
        if self.cfg.use_height_ik:
            return self._ik_configs(n)
        return super()._sample_level_configs(n)

    def _sample_targets(self, n: int, ee0: torch.Tensor) -> torch.Tensor:
        if self.cfg.use_height_ik:
            alt = sample_uniform(0.0, 0.19, (n,), self.device)
            q_ref = ik_height(alt)
            target = forward_kinematics(q_ref)
            for _ in range(5):
                bad = torch.norm(target - ee0, dim=-1) < 0.03
                if not bad.any():
                    break
                m = int(bad.sum())
                a2 = sample_uniform(0.0, 0.19, (m,), self.device)
                q_ref[bad] = ik_height(a2)
                target[bad] = forward_kinematics(q_ref[bad])
            self._last_aux = q_ref
            return target
        if self.cfg.fixed_height is not None:
            h = torch.full((n,), float(self.cfg.fixed_height), device=self.device)
            return torch.stack((torch.full_like(h, self.cfg.line_x), torch.zeros_like(h), h), dim=-1)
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
        # action_rate = torch.sum((self._actions - self._prev_actions) ** 2, dim=-1)
        action_rate = torch.sum(((self._actions - self._prev_actions) * self._limit_half) ** 2, dim=-1)
        self._prev_actions = self._actions.clone()
        if self.cfg.use_height_ik:
            joint_err = torch.sum((q - self._aux_target) ** 2, dim=-1)
            return (
                self.cfg.rew_joint_track * joint_err
                + self.cfg.rew_hold * (dist < self.cfg.hold_dist)
                + self.cfg.rew_action_rate * action_rate
                + self.cfg.rew_joint_vel * torch.sum(qd**2, dim=-1)
            )
        return (
            -dist
            + self.cfg.rew_hold * (dist < self.cfg.hold_dist)
            + self.cfg.rew_action_rate * action_rate
            + self.cfg.rew_head_level * pitch**2
            + self.cfg.rew_joint_vel * torch.sum(qd**2, dim=-1)
        )
