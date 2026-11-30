"""对比策略动作饱和程度：mean|a|、|a|>0.9 比例、q 触及动作箱边界的比例。"""
import argparse
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
sim = app_launcher.app

import os  # noqa: E402

import torch  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import WorkmateHeightPPORunnerCfg  # noqa: E402
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402

cfg = WorkmateHeightEnvCfg()
cfg.scene.num_envs = 256
raw = WorkmateHeightEnv(cfg, render_mode=None)
env = RslRlVecEnvWrapper(raw, clip_actions=1.0)
agent_cfg = WorkmateHeightPPORunnerCfg()
runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
runner.load(args_cli.checkpoint)
policy = runner.get_inference_policy(device=agent_cfg.device)

mid = raw._limit_mid
half = raw._limit_half
print(f"[probe] action box mid={mid.tolist()} half={half.tolist()}")

obs, _ = env.reset()
A, Q = [], []
with torch.inference_mode():
    for _ in range(100):
        a = policy(obs)
        obs, _, _, _ = env.step(a)
        A.append(a.clamp(-1.0, 1.0))
        Q.append(raw.robot.data.joint_pos.clone())
A = torch.cat(A)
Q = torch.cat(Q)
print(f"[probe] mean|a| = {[round(float(v), 2) for v in A.abs().mean(0).tolist()]}")
print(f"[probe] frac|a|>0.9 = {[round(float(v), 2) for v in (A.abs() > 0.9).float().mean(0).tolist()]}")
lo = mid - half
hi = mid + half
print(f"[probe] frac q at box edge (within 3% of half) = "
      f"{[round(float(v), 2) for v in (((Q - mid).abs() > 0.97 * half).float().mean(0)).tolist()]}")
print(f"[probe] q mean = {[round(float(v), 3) for v in Q.mean(0).tolist()]}")
env.close()
os._exit(0)
