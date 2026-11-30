"""第 2 课：验证 Reach 环境 reset/step 正常（不训练）。"""

from __future__ import annotations

import argparse
import os
import pathlib
import sys

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description="Verify the WorkMate reach environment.")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--steps", type=int, default=25)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402

from workmate_arm.reach_env import WorkmateReachEnv, WorkmateReachEnvCfg  # noqa: E402


def close_app(app, timeout_s: float = 30.0) -> None:
    def _force() -> None:
        import time

        time.sleep(timeout_s)
        print("[WARN] close() 未返回，强制退出", flush=True)
        os._exit(0)

    import threading

    threading.Thread(target=_force, daemon=True).start()
    app.close()


def main() -> None:
    cfg = WorkmateReachEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    env = WorkmateReachEnv(cfg)

    obs, _ = env.reset()
    print(f"[env] action_space = {env.action_space}, observation_space = {env.observation_space}")
    print(f"[env] joints = {list(env.robot.joint_names)}")
    print(f"[env] obs shape = {tuple(obs['policy'].shape)}")

    # 先走一步零动作，刷新 articulation 数据缓冲后再做 FK 对比
    obs, rew, terminated, time_outs, _ = env.step(torch.zeros(env.num_envs, 4, device=env.device))

    q = env.robot.data.joint_pos
    ee_fk = env._ee_pos_local()
    ee_sim = env.robot.data.body_pos_w[:, env.robot.body_names.index("link4")] - env.scene.env_origins
    fk_err = (ee_fk - ee_sim).abs().max().item()
    print(f"[check] FK vs PhysX 末端误差 = {fk_err:.5f} m")

    pitch = q[:, 1] + q[:, 2] + q[:, 3]
    print(f"[check] 头部俯仰 |q2+q3+q4| max = {pitch.abs().max():.4f} rad (软约束，训练后应接近 0)")
    print(f"[check] 驱动 stiffness = {env.robot.root_physx_view.get_dof_stiffnesses()[0].tolist()}")
    print(f"[check] 驱动 damping   = {env.robot.root_physx_view.get_dof_dampings()[0].tolist()}")
    print(f"[check] 驱动力矩上限 = {env.robot.root_physx_view.get_dof_max_forces()[0].tolist()}")

    rho = torch.norm(env._target_pos - torch.tensor([0.0, 0.0, 0.0977], device=env.device), dim=-1)
    print(f"[check] 目标半径 mean={rho.mean():.3f} min={rho.min():.3f} max={rho.max():.3f} m (期望 0.235-0.30)")

    dist0 = torch.norm(ee_fk - env._target_pos, dim=-1)
    print(
        f"[check] 初始距离 mean={dist0.mean():.3f} min={dist0.min():.3f} max={dist0.max():.3f} m"
        f" (阈值 {cfg.success_dist} m)"
    )

    actions = torch.zeros(env.num_envs, 4, device=env.device)
    for i in range(args_cli.steps):
        # 低通滤波随机动作：比每步全幅跳变更接近训练后策略的平滑输出
        actions = 0.9 * actions + 0.1 * (torch.rand(env.num_envs, 4, device=env.device) * 2.0 - 1.0)
        obs, rew, terminated, time_outs, _ = env.step(actions)
        if i % 5 == 0 or i == args_cli.steps - 1:
            q_now = env.robot.data.joint_pos
            dist = torch.norm(env._ee_pos_local() - env._target_pos, dim=-1)
            pitch = (q_now[:, 1] + q_now[:, 2] + q_now[:, 3]).abs().max()
            print(
                f"[step {i:2d}] rew_mean={rew.mean():.3f} dist_mean={dist.mean():.3f} "
                f"head_pitch={pitch:.3f} terminated={int(terminated.sum())} time_out={int(time_outs.sum())}"
            )

    assert torch.isfinite(obs["policy"]).all()
    print("[env] 验证完成")
    close_app(simulation_app)


if __name__ == "__main__":
    main()
