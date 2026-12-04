#!/usr/bin/env python3
"""WorkMate Gaze v3 增量控制真机部署节点（适配空闲回读 + j4 零点标定）。"""

import argparse
import json
import math
import pathlib
import time

import numpy as np
import onnxruntime as ort
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String

_CHAIN = (
    ((0.0, 0.0, 0.0521), "z"),
    ((-0.008, 0.0, 0.0456), "y"),
    ((-0.066, 0.0, 0.165), "y"),
    ((-0.128, 0.0, 0.020), "y"),
)


def _rot(angle: float, axis: str) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    if axis == "z":
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float32)


def fk_pose(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    rot = np.eye(3, dtype=np.float32)
    pos = np.zeros(3, dtype=np.float32)
    for i, (offset, axis) in enumerate(_CHAIN):
        pos = pos + rot @ np.array(offset, dtype=np.float32)
        rot = rot @ _rot(float(q[i]), axis)
    return pos, rot


def _rot_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / (np.linalg.norm(axis) + 1e-9)
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    return np.array(
        [
            [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
        ],
        dtype=np.float32,
    )


class GazePolicyNode(Node):
    def __init__(
        self,
        model_path: str,
        demo: bool,
        move_time_ms: float,
        j4_bias: float,
        sim: bool = False,
        detect: bool = False,
        person_height: float = 0.15,
        depth_min: float = 0.18,
        depth_max: float = 1.20,
        depth_alpha: float = 0.15,
        target_depth: float = 0.50,
        zone_near: float = 0.30,
        zone_far: float = 0.55,
        depth_zones: bool = True,
        focal: float = 600.0,
        v_center: float = 160.0,
        detect_alpha: float = 0.25,
        detect_deadzone_px: float = 15.0,
        action_alpha: float = 0.6,
        cat_mode: bool = True,
        sleep_pose: str = "0.0,1.9980530738830566,-1.9980530738830566,1.0053097009658813",
        sleep_ramp_s: float = 3.0,
        cat_width: float = 0.20,
        cat_hold: float = 2.0,
        sleep_gap: float = 300.0,
        sleep_duration: float = 1500.0,
        wander_period: float = 4.0,
        wander_yaw: float = 1.0,
    ):
        super().__init__("workmate_gaze_node")
        mp = pathlib.Path(model_path)
        meta = json.loads(mp.with_suffix(".json").read_text())

        self.joint_names = meta["joint_names"]
        self.offset = np.array(meta["action_offset"], dtype=np.float32)
        self.limit = np.array(meta["action_limit"], dtype=np.float32)
        self.q_lo = self.offset - self.limit
        self.q_hi = self.offset + self.limit
        self.delta_scale = np.array(meta["action_delta_scale"], dtype=np.float32)
        self.cmd_max_lead = float(meta["cmd_max_lead"])
        self.action_mode = str(meta.get("action_mode", "delta"))  # pursuit(v5+) / delta(v3/v4)
        g = np.array(meta["gaze_local_axis"], dtype=np.float32)
        self.gaze_local = g / np.linalg.norm(g)

        self.sess = ort.InferenceSession(str(mp), providers=["CPUExecutionProvider"])
        self.demo = demo
        self.sim = sim
        self.move_time_ms = float(move_time_ms)
        self.j4_bias = float(j4_bias)
        self.dt = 0.05  # 20 Hz 内部推理，对齐仿真步长
        self.pub_div = max(1, int(round((self.move_time_ms / 1000.0) / self.dt)))
        self.t0 = time.monotonic()

        self.q_meas = None
        self.q_est = None
        self.qd_est = np.zeros(4, dtype=np.float32)
        self.cmd_target = None
        self.last_pub = None
        self.prev_actions = np.zeros(4, dtype=np.float32)
        self.target = np.array([-0.35, 0.0, 0.28], dtype=np.float32)
        self.ext_target_time = 0.0

        # 2D 检测目标（npu_tracker_node 只发检测，不发控制）：
        # x=框中心 px, y=目标点 px, z=框高 px；框高估深度 + 针孔模型 → 基座系目标
        self.detect = detect
        self.focal = float(focal)
        self.v_center = float(v_center)
        self.person_height = float(person_height)
        self.depth_min = float(depth_min)
        self.depth_max = float(depth_max)
        self.depth_alpha = float(depth_alpha)
        self.target_depth = float(target_depth)
        self.zone_near = float(zone_near)
        self.zone_far = float(zone_far)
        self.depth_zones = bool(depth_zones)
        self.detect_alpha = float(detect_alpha)
        self.detect_deadzone_px = float(detect_deadzone_px)
        self.action_alpha = float(action_alpha)
        self.a_filt = np.zeros(4, dtype=np.float32)
        self._detect_seen = False
        self._depth_filt = None
        self._depth_zone = None
        self.detect_time = -1e9
        # 行为状态机（run_gaze 是手臂唯一控制者）：
        # PERSON=唤醒追脸  CAT=盯猫  SEEK=随机找猫  SLEEP=久无猫休眠
        self.person_active = False
        # 找猫开关：运行时订阅 /robot/cat_mode (Bool)；关=空闲回正前方待机
        self.cat_mode = bool(cat_mode)
        self.cat_width = float(cat_width)
        self.cat_hold = float(cat_hold)
        self.sleep_gap = float(sleep_gap)
        self.sleep_duration = float(sleep_duration)
        self.wander_period = float(wander_period)
        self.wander_yaw = float(wander_yaw)
        self.cat_time = time.monotonic()
        self._sleep_until = 0.0
        # 睡姿：显式关节位姿（模型帧），IDLE/SLEEP 锁到这组角，不走策略；
        # 进入时从当前位姿按 smoothstep 斜坡过渡，避免瞬间跳变
        self._sleep_q = np.array([float(v) for v in sleep_pose.split(",")], dtype=np.float32)
        self.sleep_ramp_s = float(sleep_ramp_s)
        self._hold_active = False
        self._hold_ramp_from = None
        self._hold_ramp_t = 0.0
        self._sleep_target = None
        self._last_state = None
        self._wander_target = None
        self._wander_next = 0.0
        self._cat_seen = False
        self._depth_filt_cat = None
        self.cat_target = np.array([-0.42, 0.0, 0.30], dtype=np.float32)
        # 表情联动：SLEEP→sleep、PERSON→listening、SEEK/CAT→seek；
        # 10s 心跳重发，压过 simple_control 的偶发 sleep/listening 消息
        self.expr_pub = self.create_publisher(String, "/robot/expression", 10)
        self._expr_state = None
        self._expr_pub_time = 0.0
        self.create_subscription(PointStamped, "/person_detection_2d", self._on_detect, 10)
        self.create_subscription(PointStamped, "/cat_detection_2d", self._on_cat, 10)
        self.create_subscription(Bool, "/robot/is_tracking_person", self._on_person_track, 10)
        self.create_subscription(Bool, "/robot/cat_mode", self._on_cat_mode, 10)
        self.create_subscription(Float32, "/cmd/move_time", self._on_move_time, 10)

        self.create_subscription(Point, "/gaze_target", self._on_target, 10)
        if self.sim:
            # 仿真身体：内部积分模拟舵机（限速 2 rad/s），自发布 /joint_states 供 RViz。
            # 模型坐标系即 URDF 系，无需 j4 零点补偿
            self.q_est = np.clip(np.array([0.0, 1.25, -0.45, 0.21], dtype=np.float32), self.q_lo, self.q_hi)
            self.q_meas = self.q_est.copy()
            self.cmd_target = self.q_est.copy()
            self._sleep_target = self._make_hold_target(self.q_est)
            self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        else:
            self.create_subscription(JointState, "/joint_states", self._on_js, 10)
            self.pubs = [self.create_publisher(Float32, f"/cmd/{name}", 10) for name in self.joint_names]
            self.time_pub = self.create_publisher(Float32, "/cmd/move_time", 10)
            self.time_pub.publish(Float32(data=self.move_time_ms))

        self.timer = self.create_timer(self.dt, self._step)
        self.step_count = 0
        self.get_logger().info(
            f"Loaded {mp.name} | sim={sim} demo={demo} detect={detect} mode={self.action_mode} "
            f"| pub={1.0 / (self.dt * self.pub_div):.1f}Hz move_time={self.move_time_ms:.0f}ms j4_bias={self.j4_bias:+.2f}"
        )

    def _on_js(self, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(n in idx for n in self.joint_names):
            return
        q = np.array([msg.position[idx[n]] for n in self.joint_names], dtype=np.float32)
        # 扣除真机平视零点偏差，映射回模型坐标系
        q[3] -= self.j4_bias
        if self.q_est is None:
            self.q_meas = q.copy()
            self.q_est = q.copy()
            self.cmd_target = np.clip(q.copy(), self.q_lo, self.q_hi)
            self._sleep_target = self._make_hold_target(q)
            return
        if float(np.max(np.abs(q - self.q_meas))) > 1e-4:
            self.q_meas = q.copy()
            self.q_est = 0.5 * self.q_est + 0.5 * q

    def _on_target(self, msg: Point):
        self.target = np.array([msg.x, msg.y, msg.z], dtype=np.float32)
        self.ext_target_time = time.monotonic()

    def _make_hold_target(self, q):
        ee, rot = fk_pose(q)
        g = rot @ self.gaze_local
        n = float(np.linalg.norm(g))
        if n < 1e-6:
            return np.array([-0.45, 0.0, 0.32], dtype=np.float32)
        return (ee + 0.5 * (g / n)).astype(np.float32)

    def _on_person_track(self, msg: Bool):
        self.person_active = bool(msg.data)
        if self.person_active:
            self._sleep_until = 0.0
            self.get_logger().info("唤醒：进入人脸跟随（PERSON）")

    def _on_move_time(self, msg: Float32):
        mt = float(np.clip(msg.data, 50.0, 1000.0))
        if abs(mt - self.move_time_ms) > 1e-6:
            self.move_time_ms = mt
            self.pub_div = max(1, int(round((self.move_time_ms / 1000.0) / self.dt)))
            self.get_logger().info(f"move_time -> {mt:.0f}ms (pub {1.0 / (self.dt * self.pub_div):.1f}Hz)")

    def _on_cat_mode(self, msg: Bool):
        self.cat_mode = bool(msg.data)
        self.get_logger().info(f"找猫模式 {'开启' if self.cat_mode else '关闭'}")

    def _synth_target(self, u, v, box_w, real_width, filt_attr):
        """单帧检测 → 基座系目标点（人脸/猫共用：框宽估深度 + 基座锚定分区）"""
        if box_w < 10.0:
            return None  # 框太小，深度不可信
        depth = float(np.clip(real_width * self.focal / box_w, self.depth_min, self.depth_max))
        filt = getattr(self, filt_attr)
        if filt is None:
            filt = depth
            fstep = 0.0
        else:
            a = self.depth_alpha
            tgt_d = (1.0 - a) * filt + a * depth
            fstep = float(np.clip(tgt_d - filt, -0.02, 0.02))
            filt += fstep
        setattr(self, filt_attr, filt)
        # 中心死区只过滤角度修正：已居中时按 0 修正，深度仍更新
        if abs(u - 320.0) < self.detect_deadzone_px and abs(v - self.v_center) < self.detect_deadzone_px:
            alpha = 0.0
            beta = 0.0
        else:
            alpha = math.atan2(u - 320.0, self.focal)
            beta = math.atan2(self.v_center - v, self.focal)
        ee, rot = fk_pose(self.q_est)
        gaze_w = rot @ self.gaze_local
        norm = float(np.linalg.norm(gaze_w))
        if norm < 1e-6:
            return None
        gaze_w = gaze_w / norm
        # 左右已按真机实测翻转：画面右 → 视线右转（alpha 原符号导致反向）
        gaze_w = _rot_axis(np.array([0.0, 0.0, 1.0], dtype=np.float32), alpha) @ gaze_w
        right = np.cross(gaze_w, np.array([0.0, 0.0, 1.0], dtype=np.float32))
        if float(np.linalg.norm(right)) > 1e-3:
            gaze_w = _rot_axis(right, beta) @ gaze_w

        base_anchor = np.array([0.0, 0.0, 0.28], dtype=np.float32)
        raw_pos = ee + filt * gaze_w
        base_dist = float(np.linalg.norm(raw_pos - base_anchor))

        if self.depth_zones:
            if base_dist < 0.45:
                self._depth_zone = "near"
            elif base_dist > 0.55:
                self._depth_zone = "far"
            depth_use = self.zone_near if self._depth_zone == "near" else self.zone_far
        else:
            depth_use = self.target_depth

        # 虚拟目标点锚定在固定基座中心，防止 near 躲避时把目标拖回 (0,0) 顶死限位
        ee_proj = float(np.dot(ee - base_anchor, gaze_w))
        t = max(0.15, depth_use - ee_proj)
        return ee + t * gaze_w

    def _on_detect(self, msg: PointStamped):
        self.detect_time = time.monotonic()
        if not self.detect or self.q_est is None:
            return
        u, v, box_w = float(msg.point.x), float(msg.point.y), float(msg.point.z)
        new_target = self._synth_target(u, v, box_w, self.person_height, "_depth_filt")
        if new_target is None:
            return
        if not self._detect_seen:
            self.target = new_target.astype(np.float32)  # 首帧直接采用
            self._detect_seen = True
        else:
            a = self.detect_alpha
            self.target = ((1.0 - a) * self.target + a * new_target).astype(np.float32)

    def _on_cat(self, msg: PointStamped):
        self.cat_time = time.monotonic()
        if not self.detect or self.q_est is None:
            return
        u, v, box_w = float(msg.point.x), float(msg.point.y), float(msg.point.z)
        new_target = self._synth_target(u, v, box_w, self.cat_width, "_depth_filt_cat")
        if new_target is None:
            return
        if not self._cat_seen:
            self.cat_target = new_target.astype(np.float32)
            self._cat_seen = True
        else:
            a = self.detect_alpha
            self.cat_target = ((1.0 - a) * self.cat_target + a * new_target).astype(np.float32)

    def _random_wander_target(self):
        yaw = float(np.random.uniform(-self.wander_yaw, self.wander_yaw))
        r = self.target_depth
        z = 0.30 + float(np.random.uniform(-0.06, 0.06))
        return np.array([-r * math.cos(yaw), -r * math.sin(yaw), z], dtype=np.float32)

    def _sync_expression(self):
        state = self._state_name()
        expr = {"PERSON": "listening", "SLEEP": "sleep", "SEEK": "seek", "CAT": "seek", "IDLE": "sleep"}.get(state, "idle")
        now = time.monotonic()
        if expr != self._expr_state or now - self._expr_pub_time > 10.0:
            msg = String()
            msg.data = expr
            self.expr_pub.publish(msg)
            self._expr_state = expr
            self._expr_pub_time = now

    def _state_name(self):
        if self.person_active:
            return "PERSON"
        if not self.cat_mode:
            return "IDLE"
        now = time.monotonic()
        if now < self._sleep_until:
            return "SLEEP"
        if now - self.cat_time < self.cat_hold:
            return "CAT"
        return "SEEK"

    def _get_target(self) -> np.ndarray:
        now = time.monotonic()
        if now - self.ext_target_time < 5.0:
            return self.target
        if self.person_active:
            # 人脸目标由 _on_detect 维护；丢框 0.5s 内驻留
            return self.target
        if self.detect:
            if not self.cat_mode:
                return self._sleep_target if self._sleep_target is not None else self.target  # 找猫关闭：保持开机指向
            # 休眠管理：连续 sleep_gap 无猫 → 前方待机 sleep_duration
            if now >= self._sleep_until and now - self.cat_time > self.sleep_gap:
                self._sleep_until = now + self.sleep_duration
                self.cat_time = now  # 醒后再给一个宽限期
                self.get_logger().info(f"没有猫 {self.sleep_gap:.0f}s，休眠 {self.sleep_duration:.0f}s")
            if now < self._sleep_until:
                return self._sleep_target if self._sleep_target is not None else self.target
            if now - self.cat_time < self.cat_hold:
                return self.cat_target  # 盯猫
            # 随机转头找猫
            if self._wander_target is None or now >= self._wander_next:
                self._wander_target = self._random_wander_target()
                self._wander_next = now + self.wander_period
            return self._wander_target
        if self.demo:
            t = time.monotonic() - self.t0
            x = -0.36 + 0.14 * math.sin(0.35 * t)
            y = 0.24 * math.sin(0.50 * t)
            z = 0.26 + 0.10 * math.sin(0.70 * t)
            return np.array([x, y, z], dtype=np.float32)
        return self.target

    def _step(self):
        if self.q_est is None or self.cmd_target is None:
            return

        if self.sim:
            # 仿真身体：限速积分逼近指令（与 policy_node 仿真播放一致）
            step = np.clip(self.cmd_target - self.q_est, -2.0 * self.dt, 2.0 * self.dt)
            self.q_est = self.q_est + step
            self.qd_est = step / self.dt
            self.q_meas = self.q_est.copy()
        else:
            tau = max(self.move_time_ms / 1000.0 * 0.5, 0.05)
            alpha = self.dt / (tau + self.dt)
            q_next = self.q_est + alpha * (self.cmd_target - self.q_est)
            self.qd_est = np.clip((q_next - self.q_est) / self.dt, -2.0, 2.0)
            self.q_est = q_next

        ee, rot = fk_pose(self.q_est)
        tgt = self._get_target()
        gaze = rot @ self.gaze_local
        rel_head = rot.T @ (tgt - ee)

        # IDLE/SLEEP：直接锁关节位姿（不走策略）——视线目标约束不了的姿态冗余
        # 进入时从当前位姿按 smoothstep 斜坡过渡到睡姿
        state = self._state_name() if self.detect else None
        if self.detect and state != self._last_state:
            self._last_state = state
            if state in ("IDLE", "SLEEP"):
                self.get_logger().info(
                    f"{state}: 斜坡回睡姿 {np.round(self._sleep_q, 2).tolist()} ({self.sleep_ramp_s:.1f}s)")

        if self.detect and state in ("IDLE", "SLEEP"):
            # 睡姿是手写直接位姿，不受策略训练限幅（q_lo/q_hi）约束
            hold_q = self._sleep_q.astype(np.float32)
            if not self._hold_active:
                self._hold_active = True
                self._hold_ramp_from = self.q_est.copy()
                self._hold_ramp_t = 0.0
            if self._hold_ramp_t < self.sleep_ramp_s:
                self._hold_ramp_t += self.dt
                u = min(1.0, self._hold_ramp_t / max(self.sleep_ramp_s, 1e-3))
                s = u * u * (3.0 - 2.0 * u)
                self.cmd_target = (self._hold_ramp_from + (hold_q - self._hold_ramp_from) * s).astype(np.float32)
            else:
                self.cmd_target = hold_q
        else:
            self._hold_active = False
            obs = np.concatenate([self.q_est, self.qd_est, ee, gaze, tgt, rel_head, self.prev_actions]).astype(np.float32)
            a = self.sess.run(None, {"obs": obs[None, :]})[0][0]
            a = np.clip(a, -1.0, 1.0)
            # 动作一阶低通：抑制真机上的高频积分振荡（保留低频跟踪）
            self.a_filt = (1.0 - self.action_alpha) * self.a_filt + self.action_alpha * a
            step = self.a_filt * self.delta_scale

            if self.action_mode == "pursuit":
                # 追踪律（v5+）：每拍以 q_est 为锚重下目标，无积分、天然无 windup
                self.cmd_target = np.clip(self.q_est + step, self.q_lo, self.q_hi).astype(np.float32)
            else:
                # 积分律（v3/v4 旧模型）：箱边反饱和 + lead 限幅
                at_hi = self.cmd_target >= self.q_hi - 1e-6
                at_lo = self.cmd_target <= self.q_lo + 1e-6
                step = np.where((at_hi & (step > 0)) | (at_lo & (step < 0)), 0.0, step).astype(np.float32)
                cmd = np.clip(self.cmd_target + step, self.q_lo, self.q_hi)
                self.cmd_target = np.clip(cmd, self.q_est - self.cmd_max_lead, self.q_est + self.cmd_max_lead)
                self.cmd_target = np.clip(self.cmd_target, self.q_lo, self.q_hi)
            self.prev_actions = a

        if self.sim:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joint_names)
            msg.position = [float(v) for v in self.q_est]
            msg.velocity = [float(v) for v in self.qd_est]
            self.pub_js.publish(msg)
            cmd_show = self.cmd_target
        else:
            # 下发前把 j4 零点偏差加回真机坐标系，并做硬件安全限幅
            real_cmd = self.cmd_target.copy()
            real_cmd[3] = float(np.clip(real_cmd[3] + self.j4_bias, -0.95, 2.2))
            if self.step_count % self.pub_div == 0:
                changed = self.last_pub is None or float(np.max(np.abs(real_cmd - self.last_pub))) > 2e-3
                # 每 2s 强制重发一次：防止 bridge 重启时发初始台地后，静默保持的目标被覆盖
                force = self.step_count % 40 == 0
                if changed or force:
                    self.last_pub = real_cmd.copy()
                    for pub, val in zip(self.pubs, real_cmd):
                        pub.publish(Float32(data=float(val)))
            if self.step_count % 40 == 0:
                self.time_pub.publish(Float32(data=self.move_time_ms))
            cmd_show = real_cmd

        self.step_count += 1
        if self.detect:
            self._sync_expression()
        if self.step_count % 20 == 0:
            to_tgt = tgt - ee
            dist = float(np.linalg.norm(to_tgt))
            err_deg = math.degrees(math.acos(np.clip(float(np.dot(gaze, to_tgt / max(dist, 1e-4))), -1.0, 1.0)))
            depth_s = (
                f" depth={self._depth_filt:.2f}({self._depth_zone})"
                if (self.detect and self._depth_filt is not None)
                else ""
            )
            state_s = f" state={self._state_name()}" if self.detect else ""
            self.get_logger().info(
                f"tgt=({tgt[0]:+.2f},{tgt[1]:+.2f},{tgt[2]:+.2f}) | err={err_deg:4.1f}deg dist={dist:.2f}m{depth_s}{state_s} | cmd={[round(float(v), 2) for v in cmd_show]}"
            )


def main():
    default_model = pathlib.Path(__file__).resolve().parent / "workmate_gaze_v7.onnx"
    if not default_model.exists():
        default_model = pathlib.Path("/home/firefly/models/workmate_gaze_v7.onnx")

    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default=str(default_model))
    parser.add_argument("--demo", action="store_true", help="启用前方缓慢 8 字移动目标")
    parser.add_argument("--sim", action="store_true", help="仿真模式：内部运动学身体 + 发布 /joint_states（默认启用 --demo）")
    parser.add_argument("--detect", action="store_true", help="订阅 /person_detection_2d，按方向合成目标点（距离由 --depth-zones 控制）")
    parser.add_argument("--person-height", type=float, default=0.15, help="人脸有效宽度 [m]（z=脸宽，估深度用；人体框宽约 0.45，框高约 0.30）")
    parser.add_argument("--depth-min", type=float, default=0.18, help="深度估计下限 [m]（对齐训练 target_r 下限）")
    parser.add_argument("--depth-max", type=float, default=1.20, help="深度估计上限 [m]（v7 实测可用 1.2）")
    parser.add_argument("--depth-alpha", type=float, default=0.15, help="深度滤波系数")
    parser.add_argument("--target-depth", type=float, default=0.50, help="固定目标距离 [m]（仅 --no-depth-zones 时使用）")
    parser.add_argument("--zone-near", type=float, default=0.30, help="近档目标距离 [m]")
    parser.add_argument("--zone-far", type=float, default=0.55, help="远档目标距离 [m]")
    parser.add_argument(
        "--depth-zones",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="深度滞回分区控制目标距离（默认开；--no-depth-zones 回退固定距离）",
    )
    parser.add_argument("--focal", type=float, default=600.0, help="针孔焦距 [px]（640x480）")
    parser.add_argument("--v-center", type=float, default=160.0, help="画面纵向中心 [px]（俯仰零点，v7 实测 160）")
    parser.add_argument("--detect-alpha", type=float, default=0.25, help="检测目标一阶低通系数（新值权重）")
    parser.add_argument("--detect-deadzone", type=float, default=15.0, help="中心死区 [px]（死区内不做角度修正，深度仍更新）")
    parser.add_argument("--action-alpha", type=float, default=0.6, help="策略动作一阶低通系数（新值权重，1=关闭）")
    parser.add_argument(
        "--cat-mode",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="找猫开关初始值（运行时可发 /robot/cat_mode Bool 切换）",
    )
    parser.add_argument("--sleep-pose", type=str,
                        default="0.0,1.9980530738830566,-1.9980530738830566,1.0053097009658813",
                        help="睡姿关节角（模型帧，逗号分隔）")
    parser.add_argument("--sleep-ramp", type=float, default=3.0, help="进入睡姿的 smoothstep 斜坡时长 [s]（0=直接跳）")
    parser.add_argument("--cat-width", type=float, default=0.20, help="猫体宽 [m]（框宽估深度）")
    parser.add_argument("--cat-hold", type=float, default=2.0, help="盯猫保持时长 [s]")
    parser.add_argument("--sleep-gap", type=float, default=300.0, help="连续无猫多久进入休眠 [s]")
    parser.add_argument("--sleep-duration", type=float, default=1500.0, help="休眠时长 [s]")
    parser.add_argument("--wander-period", type=float, default=4.0, help="找猫随机目标刷新周期 [s]")
    parser.add_argument("--wander-yaw", type=float, default=1.0, help="找猫左右扫视幅度 [rad]")
    parser.add_argument("--move-time", type=float, default=200.0, help="舵机运动时间 [ms]")
    parser.add_argument("--j4-bias", type=float, default=0.0, help="真机 j4 平视零点偏移 [rad]（v7 冻结值 0.0）")
    args = parser.parse_args()

    model = args.model or str(default_model)
    demo = args.demo or args.sim
    rclpy.init()
    node = GazePolicyNode(
        model,
        demo,
        args.move_time,
        args.j4_bias,
        sim=args.sim,
        detect=args.detect,
        person_height=args.person_height,
        depth_min=args.depth_min,
        depth_max=args.depth_max,
        depth_alpha=args.depth_alpha,
        target_depth=args.target_depth,
        zone_near=args.zone_near,
        zone_far=args.zone_far,
        depth_zones=args.depth_zones,
        focal=args.focal,
        v_center=args.v_center,
        detect_alpha=args.detect_alpha,
        detect_deadzone_px=args.detect_deadzone,
        action_alpha=args.action_alpha,
        cat_mode=args.cat_mode,
        sleep_pose=args.sleep_pose,
        sleep_ramp_s=args.sleep_ramp,
        cat_width=args.cat_width,
        cat_hold=args.cat_hold,
        sleep_gap=args.sleep_gap,
        sleep_duration=args.sleep_duration,
        wander_period=args.wander_period,
        wander_yaw=args.wander_yaw,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
