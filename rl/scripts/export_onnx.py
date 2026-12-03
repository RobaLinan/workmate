"""导出策略为 ONNX 并用 onnxruntime 验证一致性。

用法（容器内）:
    /isaac-sim/python.sh scripts/export_onnx.py --task height \
        --checkpoint logs/rsl_rl/workmate_height/<run>/model_299.pt \
        --out exports/workmate_height.onnx
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import sys

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(ROOT))

from isaaclab.app import AppLauncher  # noqa: E402

parser = argparse.ArgumentParser(description="Export policy to ONNX.")
parser.add_argument("--task", type=str, default="height", choices=["reach", "height", "gaze"])
parser.add_argument("--checkpoint", type=str, required=True)
parser.add_argument("--out", type=str, required=True)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402
import torch  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from workmate_arm.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    WorkmateGazePPORunnerCfg,
    WorkmateHeightPPORunnerCfg,
    WorkmateReachPPORunnerCfg,
)
from workmate_arm.gaze_env import WorkmateGazeEnv, WorkmateGazeEnvCfg  # noqa: E402
from workmate_arm.height_env import WorkmateHeightEnv, WorkmateHeightEnvCfg  # noqa: E402
from workmate_arm.reach_env import (  # noqa: E402
    JOINT_NAMES,
    WorkmateReachEnv,
    WorkmateReachEnvCfg,
)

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
    elif args_cli.task == "gaze":
        env_cfg, env_cls, agent_cls = WorkmateGazeEnvCfg(), WorkmateGazeEnv, WorkmateGazePPORunnerCfg
    else:
        env_cfg, env_cls, agent_cls = WorkmateReachEnvCfg(), WorkmateReachEnv, WorkmateReachPPORunnerCfg
    env_cfg.scene.num_envs = 1
    env_cfg.seed = 7
    raw_env = env_cls(env_cfg)
    env = RslRlVecEnvWrapper(raw_env, clip_actions=1.0)

    agent_cfg = agent_cls()
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device="cuda:0")
    runner.load(args_cli.checkpoint)
    ac = runner.alg.policy
    ac.to("cpu")
    policy = torch.nn.Sequential(ac.actor_obs_normalizer, ac.actor).eval()

    obs_dim = env.observation_space.shape[-1]
    dummy = torch.zeros(1, obs_dim)
    out_path = pathlib.Path(args_cli.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        policy,
        dummy,
        str(out_path),
        input_names=["obs"],
        output_names=["action"],
        opset_version=17,
        do_constant_folding=True,
    )
    print(f"[export] saved {out_path} ({out_path.stat().st_size / 1024:.1f} KiB)")

    session = ort.InferenceSession(str(out_path), providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(8):
        x = torch.from_numpy(rng.standard_normal((1, obs_dim)).astype(np.float32))
        with torch.no_grad():
            y_torch = policy(x).numpy()
        y_onnx = session.run(None, {"obs": x.numpy()})[0]
        worst = max(worst, float(np.abs(y_torch - y_onnx).max()))
    print(f"[export] torch vs onnxruntime max |diff| = {worst:.2e}")

    is_gaze = args_cli.task == "gaze"
    meta = {
        "task": args_cli.task,
        "checkpoint": str(args_cli.checkpoint),
        "obs_dim": int(obs_dim),
        "action_dim": int(env.num_actions),
        "joint_names": list(JOINT_NAMES),
        "action_limit": [float(v) for v in env.unwrapped._limit_half.tolist()],
        "action_offset": [float(v) for v in env.unwrapped._limit_mid.tolist()],
        "target_mode": "gaze" if is_gaze else ("height_ik" if getattr(env_cfg, "use_height_ik", False) else "line"),
        "ik_params": {"L1": 0.169, "L2": 0.127, "X": 0.15, "MIN_X": 0.08, "R_MAX": 0.294, "J4_OFFSET": 0.3},
        "target_x": float(getattr(env_cfg, "line_x", 0.18)),
        "alt_z0": 0.10,
        "obs_layout": (
            ["joint_pos(4)", "joint_vel(4)", "ee_pos(3)", "gaze_dir(3)", "target_pos(3)", "rel_head(3)", "prev_actions(4)"]
            if is_gaze
            else ["joint_pos(4)", "joint_vel(4)", "ee_pos(3)", "target_pos(3)"]
        ),
        "note": "gaze 为增量控制；其余任务为绝对位置控制（URDF 帧）",
    }
    if is_gaze:
        meta["action_mode"] = getattr(env_cfg, "action_mode", "delta")
        meta["action_delta_scale"] = [float(v) for v in env_cfg.action_delta_scale]
        meta["cmd_max_lead"] = float(getattr(env_cfg, "cmd_max_lead", 0.35))
        meta["gaze_local_axis"] = [float(v) for v in env_cfg.gaze_local_axis]

    meta_path = out_path.with_suffix(".json")
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f"[export] metadata {meta_path}")

    env.close()
    close_app(simulation_app)


if __name__ == "__main__":
    main()
