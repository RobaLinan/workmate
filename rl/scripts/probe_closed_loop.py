"""闭环对照：在 Isaac 里强制相同初始状态/目标，观察策略是否振荡。"""

from __future__ import annotations

import argparse
import pathlib
import sys

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--checkpoint", required=True)
p.add_argument("--task", default="height", choices=["height"])
p.add_argument("--steps", type=int, default=40)
AppLauncher.add_app_launcher_args(p)
args = p.parse_args()
app = AppLauncher(args).app

import numpy as np  # noqa: E402
import torch  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import WorkmateHeightPPORunnerCfg  # noqa: E402
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402

cfg = WorkmateHeightEnvCfg()
cfg.scene.num_envs = 1
raw = WorkmateHeightEnv(cfg)
env = RslRlVecEnvWrapper(raw, clip_actions=1.0)
agent_cfg = WorkmateHeightPPORunnerCfg()
runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device="cuda:0")
runner.load(args.checkpoint)
policy = runner.get_inference_policy(device="cuda:0")

obs, _ = env.reset()
env.unwrapped._target_pos[0] = torch.tensor([0.18, 0.0, 0.10], device=env.device)
q0 = torch.tensor([[0.0, 2.1, -0.35, -1.75]], device=env.device)
env.unwrapped.robot.write_joint_state_to_sim(q0, torch.zeros_like(q0))
env.unwrapped.scene.write_data_to_sim()
env.unwrapped.sim.forward()
env.unwrapped.scene.update(0.0)

with torch.inference_mode():
    for i in range(args.steps):
        a = policy(obs)
        obs, rew, done, extra = env.step(a)
        q = env.unwrapped.robot.data.joint_pos[0]
        ee = env.unwrapped._ee_pos_local()[0]
        if i % 5 == 0 or i == args.steps - 1:
            print(
                f"step {i:2d} q={[round(float(v),2) for v in q]} "
                f"ee=({ee[0]:.3f},{ee[1]:.3f},{ee[2]:.3f}) "
                f"a={[round(float(v),2) for v in a[0]]}"
            )
