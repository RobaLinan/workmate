"""WorkMate 4 轴臂 Reach 环境：末端 link4 到达随机目标点。"""

from __future__ import annotations

import pathlib
from collections.abc import Sequence

import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import sample_uniform

from .kinematics import forward_kinematics

USD_PATH = pathlib.Path(__file__).resolve().parents[1] / "assets" / "workmate.usd"
JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4")
JOINT_LIMIT = (3.1, 1.5, 1.5, 1.5)

ROBOT_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(USD_PATH),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            fix_root_link=True,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={name: 0.0 for name in JOINT_NAMES},
        joint_vel={".*": 0.0},
    ),
    actuators={
        # 力矩上限 = 幻尔舵机堵转扭矩 x 0.9：HTD-35H / HTD-85H / HTD-30H / HX-12H
        # 刚度按真机位置伺服建模（内部闭环、几乎无稳态误差）：K=400 下垂 <0.005 rad。
        # 旧的 K=40 下垂可达数度，策略学会打满动作限位靠下垂到位，真机上会冲过目标。
        "joint1": ImplicitActuatorCfg(
            joint_names_expr=["joint1"],
            effort_limit_sim=3.1,
            velocity_limit_sim=2.0,
            stiffness=400.0,
            damping=5.0,
        ),
        "joint2": ImplicitActuatorCfg(
            joint_names_expr=["joint2"],
            effort_limit_sim=7.5,
            velocity_limit_sim=2.0,
            stiffness=400.0,
            damping=5.0,
        ),
        "joint3": ImplicitActuatorCfg(
            joint_names_expr=["joint3"],
            effort_limit_sim=2.6,
            velocity_limit_sim=2.0,
            stiffness=400.0,
            damping=5.0,
        ),
        "joint4": ImplicitActuatorCfg(
            joint_names_expr=["joint4"],
            effort_limit_sim=1.1,
            velocity_limit_sim=2.0,
            stiffness=400.0,
            damping=5.0,
        ),
    },
)


@configclass
class WorkmateReachEnvCfg(DirectRLEnvCfg):
    decimation = 10
    episode_length_s = 5.0
    action_space = 4
    observation_space = 14
    state_space = 0

    sim: SimulationCfg = SimulationCfg(dt=0.005, render_interval=decimation)
    robot_cfg: ArticulationCfg = ROBOT_CFG.replace(prim_path="/World/envs/env_.*/Robot")

    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=64, env_spacing=2.0, replicate_physics=True, clone_in_fabric=True
    )

    # 动作范围：q_target = offset + a * limit
    joint_action_limit = JOINT_LIMIT
    joint_action_offset = (0.0, 0.0, 0.0, 0.0)
    reset_q23_max = 1.35
    action_lag_alpha_range = (1.0, 1.0)  # 动作一阶滞后系数范围（1=无滞后）
    # 目标从"头部水平可达"的构型空间采样（FK 生成），保证任务本身可行
    success_dist = 0.02
    rew_success = 4.0
    rew_action_rate = -0.01
    rew_head_level = -5.0  # 头部水平软约束：rew = -w * (q2+q3+q4)^2


class WorkmateReachEnv(DirectRLEnv):
    cfg: WorkmateReachEnvCfg

    def __init__(self, cfg: WorkmateReachEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._joint_ids, joint_names = self.robot.find_joints(list(JOINT_NAMES), preserve_order=True)
        if list(joint_names) != list(JOINT_NAMES):
            raise RuntimeError(f"关节顺序不符: {joint_names}")
        self._limit_half = torch.tensor(self.cfg.joint_action_limit, device=self.device)
        self._limit_mid = torch.tensor(self.cfg.joint_action_offset, device=self.device)
        self._target_pos = torch.zeros(self.num_envs, 3, device=self.device)
        self._actions = torch.zeros(self.num_envs, 4, device=self.device)
        self._prev_actions = torch.zeros(self.num_envs, 4, device=self.device)
        self._joint_targets = torch.zeros(self.num_envs, 4, device=self.device)
        self._lag_target = torch.zeros(self.num_envs, 4, device=self.device)
        self._lag_alpha = torch.ones(self.num_envs, 1, device=self.device)
        self._last_aux = None
        self._aux_target = torch.zeros(self.num_envs, 4, device=self.device)
        self._dist = torch.ones(self.num_envs, device=self.device)

    def _setup_scene(self):
        self.robot = Articulation(self.cfg.robot_cfg)
        # 本地静态地板：GroundPlaneCfg 会去 S3 拉默认环境 USD，离线环境不可用
        floor_cfg = sim_utils.CuboidCfg(
            size=(200.0, 200.0, 0.02),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0
            ),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.25, 0.25, 0.25)),
        )
        floor_cfg.func("/World/ground", floor_cfg, translation=(0.0, 0.0, -0.01))
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[])
        self.scene.articulations["robot"] = self.robot
        light_cfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light_cfg.func("/World/Light", light_cfg)

    def _joint_pos(self) -> torch.Tensor:
        return self.robot.data.joint_pos[:, self._joint_ids]

    def _ee_pos_local(self) -> torch.Tensor:
        return forward_kinematics(self._joint_pos())

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self._actions = torch.clamp(actions, -1.0, 1.0)
        desired = self._limit_mid + self._actions * self._limit_half
        if self.cfg.action_lag_alpha_range[1] < 1.0:
            self._lag_target = self._lag_alpha * self._lag_target + (1.0 - self._lag_alpha) * desired
            self._joint_targets = self._lag_target
        else:
            self._joint_targets = desired

    def _apply_action(self) -> None:
        self.robot.set_joint_position_target(self._joint_targets, joint_ids=self._joint_ids)

    def _get_observations(self) -> dict:
        q = self._joint_pos()
        qd = self.robot.data.joint_vel[:, self._joint_ids]
        ee = forward_kinematics(q)
        obs = torch.cat((q, qd, ee, self._target_pos), dim=-1)
        return {"policy": obs}

    def _get_rewards(self) -> torch.Tensor:
        dist = self._dist
        q = self._joint_pos()
        pitch = q[:, 1] + q[:, 2] + q[:, 3]
        action_rate = torch.sum((self._actions - self._prev_actions) ** 2, dim=-1)
        self._prev_actions = self._actions.clone()
        return (
            -dist
            + self.cfg.rew_success * (dist < self.cfg.success_dist)
            + self.cfg.rew_action_rate * action_rate
            + self.cfg.rew_head_level * pitch**2
        )

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        self._dist = torch.norm(self._ee_pos_local() - self._target_pos, dim=-1)
        terminated = self._dist < self.cfg.success_dist
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return terminated, time_out

    def _sample_targets(self, n: int, ee0: torch.Tensor) -> torch.Tensor:
        target = forward_kinematics(self._sample_level_configs(n))
        for _ in range(10):
            bad = (target[:, 2] < 0.05) | (torch.norm(target - ee0, dim=-1) < 0.08)
            if not bad.any():
                break
            target[bad] = forward_kinematics(self._sample_level_configs(int(bad.sum())))
        return target

    def _sample_level_configs(self, n: int) -> torch.Tensor:
        """在动作中心附近采样头部水平（q4=-(q2+q3)）的构型。"""
        lim, mid = self._limit_half, self._limit_mid
        r = lambda: sample_uniform(-0.9, 0.9, (n,), self.device)  # noqa: E731
        q1 = mid[0] + r() * lim[0]
        q2 = mid[1] + r() * lim[1]
        q3 = mid[2] + r() * lim[2]
        for _ in range(10):
            bad = (q2 + q3).abs() > self.cfg.reset_q23_max
            if not bad.any():
                break
            m = int(bad.sum())
            q2[bad] = mid[1] + sample_uniform(-0.9, 0.9, (m,), self.device) * lim[1]
            q3[bad] = mid[2] + sample_uniform(-0.9, 0.9, (m,), self.device) * lim[2]
        return torch.stack((q1, q2, q3, -(q2 + q3)), dim=-1)

    def _reset_idx(self, env_ids: Sequence[int] | None):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        n = len(env_ids)

        q = self._sample_level_configs(n)
        qd = torch.zeros_like(q)
        self.robot.write_joint_state_to_sim(q, qd, None, env_ids)
        self.robot.data.joint_pos[env_ids] = q
        self.robot.data.joint_vel[env_ids] = qd

        ee0 = forward_kinematics(q)
        self._target_pos[env_ids] = self._sample_targets(n, ee0)
        if self._last_aux is not None:
            self._aux_target[env_ids] = self._last_aux
            self._last_aux = None
        lo, hi = self.cfg.action_lag_alpha_range
        self._lag_alpha[env_ids] = torch.empty((n, 1), device=self.device).uniform_(lo, hi)
        self._lag_target[env_ids] = q
        self._actions[env_ids] = 0.0
        self._prev_actions[env_ids] = 0.0
        self._joint_targets[env_ids] = q
        self._dist[env_ids] = 1.0
