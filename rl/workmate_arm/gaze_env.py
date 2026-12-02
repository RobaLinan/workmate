"""WorkMate 4 轴臂皮克斯台灯式任务：凝视移动目标 + 保持社交距离（v3 增量控制去抖版）。"""

from __future__ import annotations

import math
from collections.abc import Sequence

import torch

from isaaclab.utils import configclass
from isaaclab.utils.math import sample_uniform

from .kinematics import forward_kinematics_pose
from .reach_env import WorkmateReachEnv, WorkmateReachEnvCfg


@configclass
class WorkmateGazeEnvCfg(WorkmateReachEnvCfg):
    episode_length_s = 8.0
    # q(4) + qd(4) + ee_pos(3) + gaze_dir(3) + target_pos(3) + rel_head(3) + prev_actions(4)
    observation_space = 24

    # 真机安全区间：[q_lo, q_hi] = offset ± limit
    # j1[-2.6, 2.6]  j2[0.1, 1.9]  j3[-1.8, 1.8]  j4[-0.95, 2.2]
    joint_action_offset = (0.0, 1.0, -0.1, 0.25)
    joint_action_limit = (2.5, 0.7, 1.25, 1.10)
    # 增量控制每步最大步长 [rad/step]（20 Hz 下对应 1.6 / 1.0 / 1.4 / 1.4 rad/s）
    action_delta_scale = (0.08, 0.05, 0.07, 0.07)
    # 防积分饱和：指令目标最多领先实际关节角 0.35 rad
    cmd_max_lead = 0.35
    # 沿用真机验证有效的动作滞后随机化
    action_lag_alpha_range = (0.4, 0.8)

    # 实测平视姿态 q2+q3+q4 ≈ 1.01 rad；视线轴 = 平视方向在 link4 局部系下的
    # 表示，角度与 level_pitch_offset 是同一个标定量，派生自它以防再次失配
    level_pitch_offset = 1.01
    gaze_local_axis = (-math.cos(level_pitch_offset), 0.0, -math.sin(level_pitch_offset))
    rest_q = (0.0, 1.25, -0.45, -0.55)

    # 目标采样区域（URDF base 坐标系，正前方为 -X）
    target_yaw_range = (-2.0, 2.0)      # 左右 ±115°
    target_r_range = (0.18, 0.60)       # 水平距离
    target_z_range = (0.10, 0.50)       # 高度范围
    target_move_prob = 0.7              # 70% 缓慢移动，30% 静止
    target_speed_range = (0.04, 0.12)   # 漂移速度 [m/s]

    # 奖励权重
    pref_dist = 0.32          # 舒适社交距离 [m]
    rew_gaze_cos = 1.0        # 全局余弦引导
    rew_gaze_mid = 1.5        # 宽漏斗：快速拉进 15°
    gaze_sigma_mid = 0.50
    rew_gaze_sharp = 1.5      # 窄尖峰：锁死到 3° 内
    gaze_sigma_sharp = 0.12
    rew_dist = 0.8            # 社交距离奖励
    dist_sigma = 0.14
    rew_action_mag = -0.10    # 增量幅值惩罚（到位即停，鼓励 a -> 0）
    rew_action_acc = -0.18    # 增量变化率惩罚（直接压死加速度突变和来回微抖）
    rew_vel = -0.05           # 物理关节速度阻尼
    rew_rest = -0.04          # 仅约束 j2/j3/j4 冗余自由度保持舒展
    rew_flip = -5.0           # 防止脑袋过度后仰/低头
    flip_limit = 0.95         # 偏离平视超过 ~66° 开始惩罚
    rew_low_ee = -5.0         # 贴近桌面软警告
    rew_crash = -5.0          # 撞桌提前终止扣分
    ee_min_z_warn = 0.14
    ee_min_z_term = 0.11


class WorkmateGazeEnv(WorkmateReachEnv):
    cfg: WorkmateGazeEnvCfg

    def __init__(self, cfg: WorkmateGazeEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._q_lo = self._limit_mid - self._limit_half
        self._q_hi = self._limit_mid + self._limit_half
        self._delta_scale = torch.tensor(self.cfg.action_delta_scale, device=self.device, dtype=torch.float32)
        self._gaze_local = torch.tensor(self.cfg.gaze_local_axis, device=self.device, dtype=torch.float32)
        self._gaze_local = self._gaze_local / torch.norm(self._gaze_local)
        self._q_rest = torch.tensor(self.cfg.rest_q, device=self.device, dtype=torch.float32)

        self._cmd_target = torch.zeros(self.num_envs, 4, device=self.device)
        self._target_vel = torch.zeros(self.num_envs, 3, device=self.device)
        self._ee_pos = torch.zeros(self.num_envs, 3, device=self.device)
        self._gaze_dir = torch.zeros(self.num_envs, 3, device=self.device)
        self._gaze_angle = torch.zeros(self.num_envs, device=self.device)
        self._crashed = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def _compute_pose_and_gaze(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        pos, rot = forward_kinematics_pose(q)
        gaze = torch.einsum("nij,j->ni", rot, self._gaze_local)
        return pos, rot, gaze

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        # 覆盖父类绝对位置映射，改用增量积分 + 防积分饱和
        self._actions = torch.clamp(actions, -1.0, 1.0)
        q = self._joint_pos()
        lead = self.cfg.cmd_max_lead
        cmd = (self._cmd_target + self._actions * self._delta_scale).clamp(self._q_lo, self._q_hi)
        self._cmd_target = torch.clamp(cmd, q - lead, q + lead).clamp(self._q_lo, self._q_hi)

        if self.cfg.action_lag_alpha_range[1] < 1.0:
            self._lag_target = self._lag_alpha * self._lag_target + (1.0 - self._lag_alpha) * self._cmd_target
            self._joint_targets = self._lag_target
        else:
            self._joint_targets = self._cmd_target

        # 推进移动目标并在前方圆柱壳内反弹
        dt = self.cfg.sim.dt * self.cfg.decimation
        p = self._target_pos + self._target_vel * dt
        v = self._target_vel

        z_lo, z_hi = self.cfg.target_z_range
        hit_z = (p[:, 2] < z_lo) | (p[:, 2] > z_hi)
        v[hit_z, 2] *= -1.0
        p[:, 2] = p[:, 2].clamp(z_lo, z_hi)

        r = torch.hypot(p[:, 0], p[:, 1]).clamp(min=1e-4)
        r_lo, r_hi = self.cfg.target_r_range
        hit_r = (r < r_lo) | (r > r_hi)
        if hit_r.any():
            nx = p[hit_r, 0] / r[hit_r]
            ny = p[hit_r, 1] / r[hit_r]
            vr = v[hit_r, 0] * nx + v[hit_r, 1] * ny
            v[hit_r, 0] -= 2.0 * vr * nx
            v[hit_r, 1] -= 2.0 * vr * ny
            r_clamped = r[hit_r].clamp(r_lo, r_hi)
            p[hit_r, 0] = nx * r_clamped
            p[hit_r, 1] = ny * r_clamped

        yaw = torch.atan2(-p[:, 1], -p[:, 0])
        yaw_lo, yaw_hi = self.cfg.target_yaw_range
        hit_yaw = (yaw < yaw_lo) | (yaw > yaw_hi)
        if hit_yaw.any():
            v[hit_yaw, :2] *= -1.0
            yaw_c = yaw[hit_yaw].clamp(yaw_lo, yaw_hi)
            rc = torch.hypot(p[hit_yaw, 0], p[hit_yaw, 1]).clamp(r_lo, r_hi)
            p[hit_yaw, 0] = -rc * torch.cos(yaw_c)
            p[hit_yaw, 1] = -rc * torch.sin(yaw_c)

        self._target_pos = p
        self._target_vel = v

    def _get_observations(self) -> dict:
        q = self._joint_pos()
        qd = self.robot.data.joint_vel[:, self._joint_ids]
        ee, rot, gaze = self._compute_pose_and_gaze(q)
        rel_head = torch.einsum("nji,nj->ni", rot, self._target_pos - ee)
        # 放入 prev_actions，让策略明确感知自身上一拍的速度指令
        obs = torch.cat((q, qd, ee, gaze, self._target_pos, rel_head, self._prev_actions), dim=-1)
        return {"policy": obs}

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        q = self._joint_pos()
        ee, _, gaze = self._compute_pose_and_gaze(q)
        self._ee_pos = ee
        self._gaze_dir = gaze

        to_tgt = self._target_pos - ee
        self._dist = torch.norm(to_tgt, dim=-1).clamp(min=1e-4)
        u = to_tgt / self._dist.unsqueeze(-1)
        cos_sim = torch.sum(gaze * u, dim=-1).clamp(-0.999999, 0.999999)
        self._gaze_angle = torch.acos(cos_sim)

        self._crashed = ee[:, 2] < self.cfg.ee_min_z_term
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return self._crashed, time_out

    def _get_rewards(self) -> torch.Tensor:
        q = self._joint_pos()
        qd = self.robot.data.joint_vel[:, self._joint_ids]

        cos_sim = torch.cos(self._gaze_angle)
        rew_gaze = (
            self.cfg.rew_gaze_cos * cos_sim
            + self.cfg.rew_gaze_mid * torch.exp(-((self._gaze_angle / self.cfg.gaze_sigma_mid) ** 2))
            + self.cfg.rew_gaze_sharp * torch.exp(-((self._gaze_angle / self.cfg.gaze_sigma_sharp) ** 2))
        )
        rew_dist = self.cfg.rew_dist * torch.exp(
            -(((self._dist - self.cfg.pref_dist) / self.cfg.dist_sigma) ** 2)
        )

        # 速度幅值 + 加速度突变双重平滑（均在归一化增量空间，与行程宽度解耦）
        act_mag = torch.sum(self._actions**2, dim=-1)
        act_acc = torch.sum((self._actions - self._prev_actions) ** 2, dim=-1)
        self._prev_actions = self._actions.clone()

        vel_pen = torch.sum(qd**2, dim=-1)
        rest_pen = torch.sum((q[:, 1:] - self._q_rest[1:]) ** 2, dim=-1)

        pitch_dev = (q[:, 1] + q[:, 2] + q[:, 3] - self.cfg.level_pitch_offset).abs()
        flip_pen = (pitch_dev - self.cfg.flip_limit).clamp(min=0.0) ** 2
        low_pen = (self.cfg.ee_min_z_warn - self._ee_pos[:, 2]).clamp(min=0.0)

        return (
            rew_gaze
            + rew_dist
            + self.cfg.rew_action_mag * act_mag
            + self.cfg.rew_action_acc * act_acc
            + self.cfg.rew_vel * vel_pen
            + self.cfg.rew_rest * rest_pen
            + self.cfg.rew_flip * flip_pen
            + self.cfg.rew_low_ee * low_pen
            + self.cfg.rew_crash * self._crashed.float()
        )

    def _sample_gaze_targets(self, n: int) -> tuple[torch.Tensor, torch.Tensor]:
        yaw = sample_uniform(*self.cfg.target_yaw_range, (n,), self.device)
        r = sample_uniform(*self.cfg.target_r_range, (n,), self.device)
        z = sample_uniform(*self.cfg.target_z_range, (n,), self.device)
        pos = torch.stack((-r * torch.cos(yaw), -r * torch.sin(yaw), z), dim=-1)

        vel_dir = torch.randn(n, 3, device=self.device)
        vel_dir = vel_dir / torch.norm(vel_dir, dim=-1, keepdim=True).clamp(min=1e-4)
        speed = sample_uniform(*self.cfg.target_speed_range, (n, 1), self.device)
        moving = (torch.rand(n, 1, device=self.device) < self.cfg.target_move_prob).float()
        vel = vel_dir * speed * moving
        return pos, vel

    def _reset_idx(self, env_ids: Sequence[int] | None):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super(WorkmateReachEnv, self)._reset_idx(env_ids)
        n = len(env_ids)

        lo = self._limit_mid - 0.9 * self._limit_half
        hi = self._limit_mid + 0.9 * self._limit_half
        noise = torch.stack(
            (
                sample_uniform(-1.2, 1.2, (n,), self.device),
                sample_uniform(-0.4, 0.4, (n,), self.device),
                sample_uniform(-0.6, 0.6, (n,), self.device),
                sample_uniform(-0.5, 0.5, (n,), self.device),
            ),
            dim=-1,
        )
        q = (self._q_rest + noise).clamp(lo, hi)
        qd = torch.zeros_like(q)
        self.robot.write_joint_state_to_sim(q, qd, None, env_ids)
        self.robot.data.joint_pos[env_ids] = q
        self.robot.data.joint_vel[env_ids] = qd

        tgt_pos, tgt_vel = self._sample_gaze_targets(n)
        self._target_pos[env_ids] = tgt_pos
        self._target_vel[env_ids] = tgt_vel

        a_lo, a_hi = self.cfg.action_lag_alpha_range
        self._lag_alpha[env_ids] = torch.empty((n, 1), device=self.device).uniform_(a_lo, a_hi)
        self._cmd_target[env_ids] = q
        self._lag_target[env_ids] = q
        self._joint_targets[env_ids] = q
        # 增量模式下 0 表示“原地静止”
        self._actions[env_ids] = 0.0
        self._prev_actions[env_ids] = 0.0
        self._crashed[env_ids] = False
