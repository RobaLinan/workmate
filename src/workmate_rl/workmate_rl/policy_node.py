"""高度保持策略节点：ONNX 推理 + 三种模式（sim / dry_run / run）。

sim:     内部运动学伺服模型，发布 /joint_states，供 RViz 可视化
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

from .kinematics import forward_kinematics

ALT_Z0 = 0.10  # /target_altitude=0 -> 末端 z=0.10m
ALT_MAX = 0.19  # /target_altitude=0.19 -> 末端 z=0.29m
TARGET_X = -0.18
VMAX = 2.0  # rad/s，与训练时的 velocity_limit 一致


class PolicyNode(Node):
    def __init__(self) -> None:
        super().__init__("workmate_policy")
        self.declare_parameter("mode", "sim")
        self.declare_parameter("model_path", "")
        self.declare_parameter("rate_hz", 20.0)
        self.mode = self.get_parameter("mode").value
        if self.mode not in ("sim", "dry_run", "run"):
            raise ValueError(f"未知 mode: {self.mode}")
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)

        model_path = self.get_parameter("model_path").value
        if not model_path:
            model_path = str(
                pathlib.Path(get_package_share_directory("workmate_rl")) / "models" / "workmate_height_front.onnx"
            )
        meta = json.loads(pathlib.Path(model_path).with_suffix(".json").read_text())
        self.joint_names = list(meta["joint_names"])
        self.action_limit = np.asarray(meta["action_limit"], dtype=np.float32)
        self.action_offset = np.asarray(meta.get("action_offset", [0.0] * 4), dtype=np.float32)
        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.get_logger().info(f"model={model_path} mode={self.mode} rate={1.0 / self.dt:.1f}Hz")

        self.alt = 0.10
        self.q = None
        self.qd = np.zeros(4, dtype=np.float32)
        if self.mode == "sim":
            # 从验证过的近线构型出发，避开策略的局部坏区
            self.q = self.action_offset.copy()
            self.q[1] -= 0.35
            self.q[2] += 0.15
            self.q[3] = -(self.q[1] + self.q[2])
            self.qd = np.zeros(4, dtype=np.float32)
            self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        else:
            self._js_sub = self.create_subscription(JointState, "/joint_states", self._js_cb, 10)
        if self.mode == "run":
            self.cmd_pubs = [self.create_publisher(Float32, f"/cmd/joint{i + 1}", 10) for i in range(4)]
            self.time_pub = self.create_publisher(Float32, "/cmd/move_time", 10)
            msg = Float32()
            msg.data = 200.0
            self.time_pub.publish(msg)

        self._alt_sub = self.create_subscription(Float32, "/target_altitude", self._alt_cb, 10)
        self.tick = 0
        self._timer = self.create_timer(self.dt, self._step)

    def _alt_cb(self, msg: Float32) -> None:
        self.alt = float(np.clip(msg.data, 0.0, ALT_MAX))
        self.get_logger().info(f"altitude -> {self.alt:.3f} (z={ALT_Z0 + self.alt:.3f})")

    def _js_cb(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity))
        if all(n in pos for n in self.joint_names):
            self.q = np.array([pos[n] for n in self.joint_names], dtype=np.float32)
            if all(n in vel for n in self.joint_names):
                self.qd = np.array([vel[n] for n in self.joint_names], dtype=np.float32)

    def _target(self) -> np.ndarray:
        return np.array([TARGET_X, 0.0, ALT_Z0 + self.alt], dtype=np.float32)

    def _infer(self):
        target = self._target()
        ee = forward_kinematics(self.q)
        obs = np.concatenate([self.q, self.qd, ee, target]).astype(np.float32)[None]
        a = self.session.run(None, {"obs": obs})[0][0]
        return a.astype(np.float32), ee, target

    def _step(self) -> None:
        if self.q is None:
            return
        a, ee, target = self._infer()
        q_target = self.action_offset + np.clip(a, -1.0, 1.0) * self.action_limit

        if self.mode == "sim":
            step = np.clip(q_target - self.q, -VMAX * self.dt, VMAX * self.dt)
            self.q = self.q + step
            self.qd = step / self.dt
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joint_names)
            msg.position = self.q.tolist()
            msg.velocity = self.qd.tolist()
            self.pub_js.publish(msg)
        elif self.mode == "run":
            # 安全层：单步限速 0.1 rad + 头部俯仰保护 ±0.3 rad
            q_target = self.q + np.clip(q_target - self.q, -0.1, 0.1)
            pitch_t = float(q_target[1] + q_target[2] + q_target[3])
            if abs(pitch_t) > 0.3:
                q_target[3] = -(q_target[1] + q_target[2])
            for i, pub in enumerate(self.cmd_pubs):
                msg = Float32()
                msg.data = float(q_target[i])
                pub.publish(msg)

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
