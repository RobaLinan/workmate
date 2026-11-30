"""检查 checkpoint 的观测归一化统计与 actor 输出幅度。"""

from __future__ import annotations

import argparse
import pathlib
import sys

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--task", default="height", choices=["reach", "height"])
p.add_argument("--checkpoint", required=True)
AppLauncher.add_app_launcher_args(p)
args = p.parse_args()

app = AppLauncher(args).app

import torch  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    WorkmateHeightPPORunnerCfg,
    WorkmateReachPPORunnerCfg,
)
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402
from workmate_arm.reach_env import WorkmateReachEnv, WorkmateReachEnvCfg  # noqa: E402

if args.task == "height":
    env_cfg, env_cls, agent_cls = WorkmateHeightEnvCfg(), WorkmateHeightEnv, WorkmateHeightPPORunnerCfg
else:
    env_cfg, env_cls, agent_cls = WorkmateReachEnvCfg(), WorkmateReachEnv, WorkmateReachPPORunnerCfg
env_cfg.scene.num_envs = 1
env = RslRlVecEnvWrapper(env_cls(env_cfg), clip_actions=1.0)
agent_cfg = agent_cls()
runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device="cuda:0")
runner.load(args.checkpoint)

ac = runner.alg.policy
norm = ac.actor_obs_normalizer
print("normalizer:", type(norm).__name__)
print("norm attrs:", [a for a in dir(norm) if any(k in a for k in ("mean", "std", "var"))])
for a in dir(norm):
    if any(k in a for k in ("mean", "std", "var")):
        v = getattr(norm, a)
        if isinstance(v, torch.Tensor) and v.numel() == 14:
            print(a, [round(float(x), 3) for x in v.flatten().tolist()])
print("actor:", type(ac.actor).__name__)
net = getattr(ac.actor, "net", ac.actor)
last = net[-1]
print("actor last weight abs mean:", round(float(last.weight.abs().mean()), 3))
print("actor last bias:", [round(float(x), 2) for x in last.bias.tolist()])
