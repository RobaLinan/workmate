"""WorkMate Reach 训练入口（RSL-RL PPO）。

用法（容器内）:
    /isaac-sim/python.sh scripts/train.py --headless --num_envs 2048 --max_iterations 300 --video
"""

from __future__ import annotations

import argparse
import os
import pathlib
import sys
import time
from datetime import datetime

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description="Train WorkMate reach with RSL-RL PPO.")
parser.add_argument("--task", type=str, default="reach", choices=["reach", "height", "gaze"])
parser.add_argument("--num_envs", type=int, default=2048)
parser.add_argument("--max_iterations", type=int, default=300)
parser.add_argument("--seed", type=int, default=42)
parser.add_argument("--run_name", type=str, default="")
parser.add_argument("--fixed_height", type=float, default=None, help="诊断用：固定目标高度")
parser.add_argument("--zero_penalties", action="store_true", help="诊断用：关闭所有惩罚项")
parser.add_argument("--resume", type=str, default=None, help="从 checkpoint 续训")
parser.add_argument("--rew_head_level", type=float, default=None)
parser.add_argument("--rew_action_rate", type=float, default=None)
parser.add_argument("--rew_joint_vel", type=float, default=None)
parser.add_argument("--video", action="store_true", default=False)
parser.add_argument("--video_length", type=int, default=200)
parser.add_argument("--video_interval", type=int, default=2000)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.video:
    args_cli.enable_cameras = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import gymnasium as gym  # noqa: E402

from isaaclab.utils.dict import print_dict  # noqa: E402
from isaaclab.utils.io import dump_yaml  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    WorkmateHeightPPORunnerCfg,
    WorkmateReachPPORunnerCfg,
    WorkmateGazePPORunnerCfg,
)
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402
from workmate_arm.reach_env import WorkmateReachEnv, WorkmateReachEnvCfg  # noqa: E402
from workmate_arm.gaze_env import WorkmateGazeEnv, WorkmateGazeEnvCfg  # 


def close_app(app, timeout_s: float = 30.0) -> None:
    def _force() -> None:
        import time as _t

        _t.sleep(timeout_s)
        print("[WARN] close() 未返回，强制退出", flush=True)
        os._exit(0)

    import threading

    threading.Thread(target=_force, daemon=True).start()
    app.close()


def main() -> None:
    if args_cli.task == "height":
        env_cfg, env_cls, agent_cls = WorkmateHeightEnvCfg(), WorkmateHeightEnv, WorkmateHeightPPORunnerCfg
    elif args_cli.task == "gaze":
        env_cfg, env_cls, agent_cls = WorkmateGazeEnvCfg(), WorkmateGazeEnv, WorkmateGazePPORunnerCfg
    else:
        env_cfg, env_cls, agent_cls = WorkmateReachEnvCfg(), WorkmateReachEnv, WorkmateReachPPORunnerCfg
    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    if args_cli.fixed_height is not None and args_cli.task == "height":
        env_cfg.fixed_height = args_cli.fixed_height
    if args_cli.zero_penalties and args_cli.task == "height":
        env_cfg.rew_action_rate = 0.0
        env_cfg.rew_joint_vel = 0.0
        env_cfg.rew_head_level = 0.0
    if args_cli.task == "height":
        if args_cli.rew_head_level is not None:
            env_cfg.rew_head_level = args_cli.rew_head_level
        if args_cli.rew_action_rate is not None:
            env_cfg.rew_action_rate = args_cli.rew_action_rate
        if args_cli.rew_joint_vel is not None:
            env_cfg.rew_joint_vel = args_cli.rew_joint_vel

    agent_cfg = agent_cls()
    agent_cfg.max_iterations = args_cli.max_iterations
    agent_cfg.seed = args_cli.seed

    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    if args_cli.run_name:
        stamp += f"_{args_cli.run_name}"
    log_dir = str(ROOT / "logs" / "rsl_rl" / agent_cfg.experiment_name / stamp)
    env_cfg.log_dir = log_dir
    print(f"[INFO] log_dir = {log_dir}")

    raw_env = env_cls(env_cfg, render_mode="rgb_array" if args_cli.video else None)
    if args_cli.video:
        raw_env.sim.set_camera_view(eye=(1.0, 0.8, 0.6), target=(0.0, 0.0, 0.18))
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "train"),
            "step_trigger": lambda step: step % args_cli.video_interval == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] 录制训练视频")
        print_dict(video_kwargs, nesting=4)
        raw_env = gym.wrappers.RecordVideo(raw_env, **video_kwargs)

    env = RslRlVecEnvWrapper(raw_env, clip_actions=agent_cfg.clip_actions)
    print(f"[INFO] num_envs={env.num_envs} num_actions={env.num_actions} obs_space={env.observation_space}")

    os.makedirs(log_dir, exist_ok=True)
    dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
    dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)

    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    if args_cli.resume:
        runner.load(args_cli.resume)
        print(f"[INFO] resumed from {args_cli.resume}")
    t0 = time.time()
    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
    print(f"[INFO] 训练结束，用时 {time.time() - t0:.1f}s")

    for attr in ("writer", "logger"):
        obj = getattr(runner, attr, None)
        if obj is not None and hasattr(obj, "flush"):
            obj.flush()
    env.close()
    close_app(simulation_app)


if __name__ == "__main__":
    main()
