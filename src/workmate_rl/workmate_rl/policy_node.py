"""高度保持策略节点：ONNX 推理 + 三种模式（sim / dry_run / run）。

sim:     200Hz 连续伺服模型，20Hz 推理，发布 /joint_states，供 RViz 可视化
dry_run: 订阅真机 /joint_states，只推理和打印，不发布指令
run:     订阅真机 /joint_states，发布 /cmd/joint1..4（请先 dry_run 验证）
"""

from __future__ import annotations

import json
import pathlib

import numpy as np
import onnxruntime as ort
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .kinematics import forward_kinematics

ALT_MIN = 0.01  # 硬件下限：0.0 位姿在实物上会自碰
ALT_MAX = 0.19
VMAX = 2.0  # rad/s，与训练时的 velocity_limit 一致
INERTIA = np.array([0.005, 0.002, 0.0005, 0.00005], dtype=np.float32)
EFFORT = np.array([3.1, 7.5, 2.6, 1.1], dtype=np.float32)
KP, KD = 40.0, 2.0  # 节点植物增益（近似 Isaac 伺服）


class PolicyNode(Node):
    def __init__(self) -> None:
        super().__init__("workmate_policy")
        self.declare_parameter("mode", "sim")
        self.declare_parameter("model_path", "")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("initial_alt", 0.10)
        self.declare_parameter("cmd_rate_hz", 4.0)
        self.declare_parameter("max_delta", 0.25)
        self.declare_parameter("move_time_ms", 250.0)
        self.declare_parameter("hold_eps", 0.01)
        self.mode = self.get_parameter("mode").value
        if self.mode not in ("sim", "dry_run", "run", "gazebo"):
            raise ValueError(f"未知 mode: {self.mode}")
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)
        self.sub_div = max(1, int(round(self.dt / 0.005)))
        self.cmd_div = max(1, int(round(1.0 / (float(self.get_parameter("cmd_rate_hz").value) * self.dt))))
        self.max_delta = float(self.get_parameter("max_delta").value)
        self.move_time_ms = float(self.get_parameter("move_time_ms").value)
        self.hold_eps = float(self.get_parameter("hold_eps").value)

        model_path = self.get_parameter("model_path").value
        if not model_path:
            model_path = str(
                pathlib.Path(get_package_share_directory("workmate_rl")) / "models" / "workmate_height_servo1.onnx"
            )
        meta = json.loads(pathlib.Path(model_path).with_suffix(".json").read_text())
        self.joint_names = list(meta["joint_names"])
        self.action_limit = np.asarray(meta["action_limit"], dtype=np.float32)
        self.action_offset = np.asarray(meta.get("action_offset", [0.0] * 4), dtype=np.float32)
        self.target_x = float(meta.get("target_x", 0.18))
        self.alt_z0 = float(meta.get("alt_z0", 0.10))
        self.target_mode = meta.get("target_mode", "line")
        self.ik_params = meta.get("ik_params", {})
        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.get_logger().info(
            f"model={model_path} mode={self.mode} rate={1.0 / self.dt:.1f}Hz "
            f"target_x={self.target_x:.2f} alt_z0={self.alt_z0:.2f}"
        )

        self.alt = float(np.clip(self.get_parameter("initial_alt").value, ALT_MIN, ALT_MAX))
        self.a_filt = np.zeros(4, dtype=np.float32)
        self.q_cmd = None
        self._last_pub = None
        self.cmd_tick = 0
        self.q = None
        self.qd = np.zeros(4, dtype=np.float32)
        if self.mode == "sim":
            if self.target_mode == "height_ik":
                self.q = self._ik_height(0.10)
            else:
                self.q = self.action_offset.copy()
                self.q[3] = -(self.q[1] + self.q[2])
            self.q_target = self.q.copy()
            self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        else:
            self.q_target = np.zeros(4, dtype=np.float32)
            self._js_sub = self.create_subscription(JointState, "/joint_states", self._js_cb, 10)
        if self.mode == "gazebo":
            self.cmd_pub = self.create_publisher(JointTrajectory, "/set_joint_trajectory", 10)
            self.time_pub = self.create_publisher(Float32, "/cmd/move_time", 10)
        if self.mode == "run":
            self.cmd_pubs = [self.create_publisher(Float32, f"/cmd/joint{i + 1}", 10) for i in range(4)]
            self.time_pub = self.create_publisher(Float32, "/cmd/move_time", 10)
            msg = Float32()
            msg.data = self.move_time_ms
            self.time_pub.publish(msg)

        self._alt_sub = self.create_subscription(Float32, "/target_altitude", self._alt_cb, 10)
        self.tick = 0
        self.sub_step = 0
        self._timer = self.create_timer(0.005, self._substep)

    def _alt_cb(self, msg: Float32) -> None:
        self.alt = float(np.clip(msg.data, ALT_MIN, ALT_MAX))
        if self.target_mode == "height_ik":
            z_show = float(forward_kinematics(self._ik_height(self.alt))[2])
        else:
            z_show = self.alt_z0 + self.alt
        self.get_logger().info(f"altitude -> {self.alt:.3f} (target z={z_show:.3f})")

    def _js_cb(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity))
        if all(n in pos for n in self.joint_names):
            self.q = np.array([pos[n] for n in self.joint_names], dtype=np.float32)
            if all(n in vel for n in self.joint_names):
                self.qd = np.array([vel[n] for n in self.joint_names], dtype=np.float32)

    def _ik_height(self, alt: float) -> np.ndarray:
        L1 = self.ik_params.get("L1", 0.169)
        L2 = self.ik_params.get("L2", 0.127)
        X = self.ik_params.get("X", 0.15)
        MIN_X = self.ik_params.get("MIN_X", 0.08)
        R_MAX = self.ik_params.get("R_MAX", 0.294)
        OFF = self.ik_params.get("J4_OFFSET", 0.3)
        y = -0.1 - alt
        x = X
        r = (x * x + y * y) ** 0.5
        if r > R_MAX:
            x = max((R_MAX * R_MAX - y * y) ** 0.5, 0.0)
        x = max(x, MIN_X)
        if (x * x + y * y) ** 0.5 > R_MAX:
            y = (1.0 if y >= 0 else -1.0) * max(R_MAX * R_MAX - x * x, 0.0) ** 0.5
        c = max(-1.0, min(1.0, (x * x + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)))
        t3 = np.arccos(c)
        t2 = np.arctan2(y, x) - np.arctan2(L2 * np.sin(t3), L1 + L2 * np.cos(t3))
        j2, j3 = -t2, -t3
        j4 = j2 - j3 - np.pi / 2.0 - OFF
        return np.array([0.0, j2, j3, j4], dtype=np.float32)

    def _infer(self):
        if self.target_mode == "height_ik":
            target = forward_kinematics(self._ik_height(self.alt))
            target = target.astype(np.float32)
        else:
            target = np.array([self.target_x, 0.0, self.alt_z0 + self.alt], dtype=np.float32)
        ee = forward_kinematics(self.q)
        obs = np.concatenate([self.q, self.qd, ee, target]).astype(np.float32)[None]
        a = self.session.run(None, {"obs": obs})[0][0]
        return a.astype(np.float32), ee, target

    def _substep(self) -> None:
        if self.q is None:
            return
        self.sub_step += 1

        if self.mode == "sim":
            # 运动学平滑播放：限速连续积分（演示用，不模拟力矩/重力）
            dtp = 0.005
            step = np.clip(self.q_target - self.q, -VMAX * dtp, VMAX * dtp)
            self.q = self.q + step
            self.qd = step / dtp

        if self.sub_step % self.sub_div != 0:
            return

        a, ee, target = self._infer()
        # 部署安全层：5Hz 指令更新（对齐真机 move_time=200ms）+ 低通/限幅/死区
        self.cmd_tick += 1
        self.a_filt = 0.5 * self.a_filt + 0.5 * np.clip(a, -1.0, 1.0)
        cand = self.action_offset + self.a_filt * self.action_limit
        if self.q_cmd is None:
            self.q_cmd = self.q.copy()
        if self.cmd_tick % self.cmd_div == 0:
            ee_now = forward_kinematics(self.q)
            z_err = abs(float(ee_now[2] - target[2]))
            if z_err > self.hold_eps:  # 保持区：误差 <1cm 时冻结指令
                # 接近目标时自适应缩小步长（误差大时全速），否则大步长会跨过
                # 保持区、形成往返极限环
                step = float(np.clip(2.5 * z_err, 0.03, self.max_delta))
                delta = np.clip(cand - self.q_cmd, -step, step)
                self.q_cmd = self.q_cmd + delta
            if self.target_mode == "height_ik":
                # j4 不交给策略：按 height.py 的几何关系跟随已下发的 j2/j3，
                # 保持区冻结时也继续限速收敛，避免末端停在半路
                off = float(self.ik_params.get("J4_OFFSET", 0.3))
                j4_tgt = self.q_cmd[1] - self.q_cmd[2] - np.pi / 2.0 - off
                self.q_cmd[3] += np.clip(j4_tgt - self.q_cmd[3], -self.max_delta, self.max_delta)
        self.q_target = self.q_cmd
        self.q_cmd = self.q_target.copy()

        if self.mode == "sim":
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joint_names)
            msg.position = self.q.tolist()
            msg.velocity = self.qd.tolist()
            self.pub_js.publish(msg)
        elif self.mode in ("run", "gazebo"):
            # 真机链路的遥测是"空闲才回读"（命令流一断才刷新位置），因此指令按
            # cmd_rate_hz 节拍发布，并在保持区（目标不变）静默，让固件回读的真实
            # 位置能刷新上来；q_cmd 本身每拍限速 max_delta。
            q_safe = self.q_target.copy()
            pitch_safe = float(q_safe[1] + q_safe[2] + q_safe[3])
            if self.target_mode == "line" and abs(pitch_safe) > 0.3:
                q_safe[3] = -(q_safe[1] + q_safe[2])
            changed = (
                self._last_pub is None
                or float(np.max(np.abs(q_safe - self._last_pub))) > 1e-3
            )
            if self.cmd_tick % self.cmd_div == 0 and changed:
                self._last_pub = q_safe.copy()
                if self.mode == "gazebo":
                    traj = JointTrajectory()
                    traj.header.stamp = self.get_clock().now().to_msg()
                    traj.header.frame_id = "base_link"
                    traj.joint_names = list(self.joint_names)
                    pt = JointTrajectoryPoint()
                    pt.positions = [float(v) for v in q_safe]
                    pt.time_from_start.sec = 0
                    pt.time_from_start.nanosec = 50_000_000
                    traj.points = [pt]
                    self.cmd_pub.publish(traj)
                else:
                    for i, pub in enumerate(self.cmd_pubs):
                        msg = Float32()
                        msg.data = float(q_safe[i])
                        pub.publish(msg)

        if self.mode in ("run", "gazebo") and self.tick % 20 == 0:
            tmsg = Float32()
            tmsg.data = self.move_time_ms
            self.time_pub.publish(tmsg)
        self.tick += 1
        if self.tick % 10 == 0:
            pitch = float(self.q[1] + self.q[2] + self.q[3])
            self.get_logger().info(
                f"alt={self.alt:.3f} z_tgt={target[2]:.3f} "
                f"ee=({ee[0]:.3f},{ee[1]:.3f},{ee[2]:.3f}) pitch={pitch:.3f} a={np.round(a, 2).tolist()}"
            )


def main() -> None:
    rclpy.init()
    node = PolicyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
