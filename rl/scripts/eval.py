"""加载 checkpoint 评估 Reach 策略（成功率 / 头部俯仰 / 奖励）。

用法（容器内）:
    /isaac-sim/python.sh scripts/eval.py --headless --checkpoint <run>/model_299.pt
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

parser = argparse.ArgumentParser(description="Evaluate a trained WorkMate reach policy.")
parser.add_argument("--task", type=str, default="reach", choices=["reach", "height", "gaze"])
parser.add_argument("--checkpoint", type=str, required=True)
parser.add_argument("--num_envs", type=int, default=128)
parser.add_argument("--steps", type=int, default=100)
parser.add_argument("--settle_steps", type=int, default=0, help="从第 N 步起统计稳态指标")
parser.add_argument("--fixed_height", type=float, default=None, help="诊断用：固定目标高度")
parser.add_argument("--seed", type=int, default=7)
parser.add_argument("--video", type=str, default=None, help="mp4 输出路径；不传就不录")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.video:
    args_cli.enable_cameras = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import imageio.v2 as iio  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402
from workmate_arm.agents.rsl_rl_ppo_cfg import (  # noqa: E402
    WorkmateGazePPORunnerCfg,
    WorkmateHeightPPORunnerCfg,
    WorkmateReachPPORunnerCfg,
)
from workmate_arm.gaze_env import WorkmateGazeEnv, WorkmateGazeEnvCfg  # noqa: E402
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
    elif args_cli.task == "gaze":
        env_cfg, env_cls, agent_cls = WorkmateGazeEnvCfg(), WorkmateGazeEnv, WorkmateGazePPORunnerCfg
    else:
        env_cfg, env_cls, agent_cls = WorkmateReachEnvCfg(), WorkmateReachEnv, WorkmateReachPPORunnerCfg

    env_cfg.scene.num_envs = args_cli.num_envs
    env_cfg.seed = args_cli.seed
    if args_cli.fixed_height is not None and args_cli.task == "height":
        env_cfg.fixed_height = args_cli.fixed_height
    raw_env = env_cls(env_cfg, render_mode="rgb_array" if args_cli.video else None)
    env = RslRlVecEnvWrapper(raw_env, clip_actions=1.0)

    agent_cfg = agent_cls()
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    runner.load(args_cli.checkpoint)
    policy = runner.get_inference_policy(device=agent_cfg.device)

    writer = None
    update_marker = None
    if args_cli.video:
        import omni.usd
        from pxr import Gf, UsdGeom

        raw_env.sim.set_camera_view(eye=(-0.85, 0.75, 0.55) if args_cli.task == "gaze" else (1.0, 0.8, 0.6), target=(0.0, 0.0, 0.18))
        marker_cfg = sim_utils.SphereCfg(
            radius=0.012,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.1, 0.1)),
        )
        marker_cfg.func("/World/target_marker", marker_cfg)
        prim = omni.usd.get_context().get_stage().GetPrimAtPath("/World/target_marker")
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        translate_op = ops[0] if ops else xf.AddTranslateOp()

        def update_marker():
            tgt = raw_env.unwrapped._target_pos[0] + raw_env.unwrapped.scene.env_origins[0]
            translate_op.Set(Gf.Vec3d(float(tgt[0]), float(tgt[1]), float(tgt[2])))

        writer = iio.get_writer(args_cli.video, fps=20)

    obs, _ = env.reset()
    if update_marker is not None:
        update_marker()
    robot = env.unwrapped.robot
    episodes = successes = 0
    rew_sum = pitch_sum = pitch_max = 0.0
    succ_pitch_sum = succ_pitch_max = 0.0
    zerr_sum = intol_sum = 0.0
    zerr_ss = intol_ss = ss_count = 0
    gaze_deg_sum = dist_sum = 0.0
    q_sum = torch.zeros(4, device=env.device)
    err_sum = torch.zeros(3, device=env.device)
    stat = torch.zeros(6, device=env.device)
    stat_n = 0
    pitch_offset = float(getattr(env_cfg, "level_pitch_offset", 0.0)) if args_cli.task == "gaze" else 0.0
    
    with torch.inference_mode():
        for step_i in range(args_cli.steps):
            q_before = robot.data.joint_pos.clone()
            actions = policy(obs)
            obs, rew, dones, _ = env.step(actions)
            if writer is not None:
                update_marker()
                writer.append_data(raw_env.render())
            episodes += int(dones.sum())
            term = env.unwrapped.reset_terminated
            successes += int(term.sum())
            rew_sum += float(rew.mean())
            ee = raw_env._ee_pos_local()
            dz = (ee[:, 2] - raw_env._target_pos[:, 2]).abs()
            zerr_sum += float(dz.mean())
            intol_sum += float((dz < getattr(env_cfg, "hold_dist", 0.01)).float().mean())
            if step_i >= args_cli.settle_steps:
                zerr_ss += float(dz.mean())
                intol_ss += float((dz < getattr(env_cfg, "hold_dist", 0.01)).float().mean())
                ss_count += 1

            if args_cli.task == "gaze":
                gaze_deg_sum += float(raw_env._gaze_angle.mean()) * 180.0 / 3.14159265
                dist_sum += float(raw_env._dist.mean())

            q = robot.data.joint_pos
            q_sum += q.mean(dim=0)
            err_sum += (ee - raw_env._target_pos).abs().mean(dim=0)
            tz = raw_env._target_pos[:, 2]
            ez = ee[:, 2]
            stat += torch.stack((tz.sum(), ez.sum(), (tz * ez).sum(), (tz ** 2).sum(), (ez ** 2).sum(), (ez - tz).sum()))
            stat_n += tz.numel()
            pitch = (q[:, 1] + q[:, 2] + q[:, 3] - pitch_offset).abs()
            pitch_sum += float(pitch.mean())
            pitch_max = max(pitch_max, float(pitch.max()))
            if term.any():
                p_term = (q_before[:, 1] + q_before[:, 2] + q_before[:, 3]).abs()[term]
                succ_pitch_sum += float(p_term.sum())
                succ_pitch_max = max(succ_pitch_max, float(p_term.max()))

    print(f"[eval] checkpoint = {args_cli.checkpoint}")
    if args_cli.task == "gaze":
        print(f"[eval] episodes={episodes} crashes={successes} crash_rate={successes / max(episodes, 1):.1%}")
        print(
            f"[eval] mean |head_pitch - {pitch_offset:.2f}| = {pitch_sum / args_cli.steps:.3f} rad, "
            f"max = {pitch_max:.3f} rad"
        )
    else:
        print(f"[eval] episodes={episodes} successes={successes} success_rate={successes / max(episodes, 1):.1%}")
        print(f"[eval] mean |head_pitch| = {pitch_sum / args_cli.steps:.3f} rad, max = {pitch_max:.3f} rad")
    print(f"[eval] mean reward/step = {rew_sum / args_cli.steps:.3f}")
    print(f"[eval] mean q = {[round(float(v), 3) for v in (q_sum / args_cli.steps).tolist()]}")
    print(f"[eval] mean |ee-target| xyz = {[round(float(v), 3) for v in (err_sum / args_cli.steps).tolist()]}")
    if stat_n:
        t_m, e_m, te, t2, e2, de = (stat / stat_n).tolist()
        vt = t2 - t_m * t_m
        ve = e2 - e_m * e_m
        corr = (te - t_m * e_m) / max((vt * ve) ** 0.5, 1e-9)
        print(f"[eval] target_z mean={t_m:.3f} std={vt**0.5:.3f} | ee_z mean={e_m:.3f} std={ve**0.5:.3f} | corr={corr:.2f} | mean(ee_z-tgt_z)={de:.3f}")
    if args_cli.task == "height":
        print(f"[eval] mean |z-h| = {zerr_sum / args_cli.steps:.4f} m, in-tolerance fraction = {intol_sum / args_cli.steps:.1%}")
        if ss_count:
            print(
                f"[eval] 稳态（step>={args_cli.settle_steps}）: mean |z-h| = {zerr_ss / ss_count:.4f} m, "
                f"in-tolerance = {intol_ss / ss_count:.1%}"
            )
    if args_cli.task == "gaze":
        print(
            f"[eval] mean gaze_err = {gaze_deg_sum / args_cli.steps:.2f} deg, "
            f"mean dist = {dist_sum / args_cli.steps:.3f} m, crashes = {successes}"
        )
    if successes and args_cli.task == "reach":
        print(f"[eval] 成功时 |head_pitch| mean = {succ_pitch_sum / successes:.3f} rad, max = {succ_pitch_max:.3f} rad")

    if writer is not None:
        writer.close()
    env.close()
    close_app(simulation_app)


if __name__ == "__main__":
    main()
