"""量化策略抖动：动作变化 RMS、关节速度统计、方向反转、频谱。

用法（容器内）:
    /isaac-sim/python.sh scripts/analyze_jitter.py --task height \
        --checkpoint logs/rsl_rl/workmate_height/<run>/model_299.pt --steps 100 --settle 20
"""

from __future__ import annotations

import argparse
import os
import pathlib
import sys

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description="Quantify policy jitter.")
parser.add_argument("--task", type=str, default="height", choices=["reach", "height"])
parser.add_argument("--checkpoint", type=str, required=True)
parser.add_argument("--steps", type=int, default=100)
parser.add_argument("--settle", type=int, default=20)
parser.add_argument("--const_actions", action="store_true", help="开环对照：不给策略，恒定动作")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    WorkmateHeightPPORunnerCfg,
    WorkmateReachPPORunnerCfg,
)
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402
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
    if args_cli.task == "height":
        env_cfg, env_cls, agent_cls = WorkmateHeightEnvCfg(), WorkmateHeightEnv, WorkmateHeightPPORunnerCfg
    else:
        env_cfg, env_cls, agent_cls = WorkmateReachEnvCfg(), WorkmateReachEnv, WorkmateReachPPORunnerCfg
    env_cfg.scene.num_envs = 1
    env_cfg.seed = 7
    raw_env = env_cls(env_cfg)
    env = RslRlVecEnvWrapper(raw_env, clip_actions=1.0)

    agent_cfg = agent_cls()
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    runner.load(args_cli.checkpoint)
    policy = runner.get_inference_policy(device=agent_cfg.device)

    obs, _ = env.reset()
    acts, vels = [], []
    with torch.inference_mode():
        for _ in range(args_cli.steps):
            a = torch.zeros(1, 4, device=env.device) if args_cli.const_actions else policy(obs)
            obs, _, _, _ = env.step(a)
            acts.append(a[0].detach().cpu())
            vels.append(env.unwrapped.robot.data.joint_vel[0].detach().cpu())

    A = torch.stack(acts)
    Q = torch.stack(vels)
    dt = env.unwrapped.step_dt
    sl = slice(args_cli.settle, None)

    dA = (A[1:] - A[:-1])[sl]
    rms = dA.pow(2).mean(0).sqrt()
    qd_std = Q[sl].std(0)
    qd_abs = Q[sl].abs().mean(0)

    sign = torch.sign(Q[sl])
    zc_per_s = (sign[1:] != sign[:-1]).float().sum(0) / (Q[sl].shape[0] * dt)

    x = Q[sl] - Q[sl].mean(0)
    win = torch.hann_window(x.shape[0]).unsqueeze(-1)
    mag = torch.fft.rfft(x * win, dim=0).abs()
    mag[0] = 0.0
    freqs = torch.fft.rfftfreq(x.shape[0], d=dt)
    peak_hz = freqs[mag.argmax(0)]
    hf_ratio = mag[freqs >= 3.0].pow(2).sum(0) / mag.pow(2).sum(0)

    names = ["joint1", "joint2", "joint3", "joint4"]
    print(f"[jit] steps={args_cli.steps} settle={args_cli.settle} dt={dt:.3f}s")
    print(f"{'joint':8s} {'dA_rms':>8s} {'qd_std':>8s} {'qd_abs':>8s} {'rev/s':>7s} {'peak_Hz':>8s} {'HF>3Hz':>7s}")
    for i, n in enumerate(names):
        print(
            f"{n:8s} {rms[i]:8.4f} {qd_std[i]:8.3f} {qd_abs[i]:8.3f} "
            f"{zc_per_s[i]:7.2f} {peak_hz[i]:8.2f} {hf_ratio[i]:7.1%}"
        )
    print("[jit] dA_rms=动作步间变化RMS(归一化动作), qd=关节速度rad/s, rev/s=速度方向反转次数/秒")
    amax = A[sl].abs().max(0).values
    print(f"[jit] max|a| = {[round(float(v),2) for v in amax]}")
    dA_all = (A[1:] - A[:-1]).abs().max(1).values
    top = torch.topk(dA_all, 3).indices.tolist()
    for idx in sorted(top):
        print(f"[jit] jump at step {idx}: a={[round(float(v),2) for v in A[idx]]} -> {[round(float(v),2) for v in A[idx+1]]}")
    close_app(simulation_app)


if __name__ == "__main__":
    main()
