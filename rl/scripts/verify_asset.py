#!/usr/bin/env python3
"""第一课：验证 WorkMate 4 轴臂 USD 资产。

加载 USD -> 打印关节/连杆/质量 -> 下发目标角 -> 打印关节实际角。
用法（容器内）: /isaac-sim/python.sh scripts/verify_asset.py --headless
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

parser = argparse.ArgumentParser(description="Spawn WorkMate USD and command the joints.")
parser.add_argument("--steps", type=int, default=200)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import ArticulationCfg, AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

USD_PATH = ROOT / "assets" / "workmate.usd"
JOINTS = ("joint1", "joint2", "joint3", "joint4")
HOME = (0.0, 1.5, -1.2, 0.5)
TARGET = (0.2, 0.8, -0.6, 0.2)

ROBOT_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(USD_PATH),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            fix_root_link=True,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={name: HOME[i] for i, name in enumerate(JOINTS)},
        joint_vel={".*": 0.0},
    ),
    actuators={
        "arm": ImplicitActuatorCfg(
            joint_names_expr=list(JOINTS),
            effort_limit_sim=50.0,
            stiffness=40.0,
            damping=2.0,
        ),
    },
)


@configclass
class _SceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DistantLightCfg(intensity=2000.0))
    robot: ArticulationCfg = ROBOT_CFG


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
    print(f"[asset] USD = {USD_PATH} ({USD_PATH.stat().st_size / 1024:.1f} KiB)")

    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=0.005, device="cuda:0"))
    scene = InteractiveScene(_SceneCfg(num_envs=1, env_spacing=2.0))
    sim.reset()

    robot = scene["robot"]
    print(f"[asset] num_joints = {robot.num_joints}")
    print(f"[asset] joint names = {list(robot.joint_names)}")
    print(f"[asset] body names  = {list(robot.body_names)}")
    print(f"[asset] num_bodies  = {len(robot.body_names)}")

    masses = robot.root_physx_view.get_masses()[0]
    for name, m in zip(robot.body_names, masses.tolist()):
        print(f"[asset] mass {name:>8s} = {m:.3f} kg")
    print(f"[asset] total mass = {float(torch.sum(masses)):.3f} kg")
    print(f"[asset] joint limits = {robot.data.joint_limits[0].tolist()}")

    print(f"[sim] after sim.reset(): q={[round(v, 3) for v in robot.data.joint_pos[0].tolist()]}")
    home = torch.tensor([HOME], device=sim.device, dtype=torch.float32)
    robot.write_joint_state_to_sim(home, torch.zeros_like(home))
    scene.write_data_to_sim()

    ee_id = robot.body_names.index("link4")
    target = torch.tensor([TARGET], device=sim.device, dtype=torch.float32)
    dt = sim.get_physics_dt()

    for i in range(args_cli.steps):
        robot.set_joint_position_target(target)
        scene.write_data_to_sim()
        sim.step()
        scene.update(dt)
        if i % 50 == 0 or i == args_cli.steps - 1:
            q = [round(v, 3) for v in robot.data.joint_pos[0].tolist()]
            ee = [round(v, 4) for v in robot.data.body_pos_w[0, ee_id].tolist()]
            print(f"[sim] step {i:3d} joint_pos={q} link4_xyz={ee}")

    err = (robot.data.joint_pos[0] - torch.tensor(TARGET, device=sim.device)).abs().max().item()
    print(f"[sim] max |q_target - q| = {err:.4f} rad")
    print("[asset] 验证完成")
    close_app(simulation_app)


if __name__ == "__main__":
    main()
