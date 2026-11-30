"""在近线状态网格上统计策略输出的合理性（部署鲁棒性检查）。"""

from __future__ import annotations

import argparse
import json

import numpy as np
import onnxruntime as ort

_CHAIN = (
    ((0.0, 0.0, 0.0521), "z"),
    ((-0.008, 0.0, 0.0456), "y"),
    ((-0.066, 0.0, 0.165), "y"),
    ((-0.128, 0.0, 0.020), "y"),
)


def fk(q):
    rot, pos = np.eye(3), np.zeros(3)
    for i, (off, axis) in enumerate(_CHAIN):
        pos = pos + rot @ np.asarray(off)
        c, s = np.cos(q[i]), np.sin(q[i])
        r = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) if axis == "z" else np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        rot = rot @ r
    return pos


p = argparse.ArgumentParser()
p.add_argument("--onnx", required=True)
p.add_argument("--n", type=int, default=2000)
args = p.parse_args()

meta = json.load(open(str(args.onnx).replace(".onnx", ".json")))
lim = np.asarray(meta["action_limit"], np.float32)
off = np.asarray(meta.get("action_offset", [0.0] * 4), np.float32)
sess = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])

rng = np.random.default_rng(0)
sane = 0
bad_examples = []
z_errs = []
for _ in range(args.n):
    q = off.copy()
    q[0] += rng.uniform(-0.05, 0.05)
    q[1] += rng.uniform(-0.4, 0.4)
    q[2] += rng.uniform(-0.3, 0.3)
    q[3] = -(q[1] + q[2])
    ee = fk(q)
    z = rng.uniform(0.10, 0.29)
    tgt = np.array([0.18, 0.0, z], np.float32)
    obs = np.concatenate([q.astype(np.float32), np.zeros(4, np.float32), ee.astype(np.float32), tgt])[None]
    a = sess.run(None, {"obs": obs})[0][0]
    qt = off + np.clip(a, -1, 1) * lim
    ok = 1.2 <= qt[1] <= 2.9 and -1.2 <= qt[2] <= 0.4 and abs(qt[1] + qt[2] + qt[3]) < 0.6
    sane += int(ok)
    z_errs.append(abs(ee[2] - z))
    if not ok and len(bad_examples) < 3:
        bad_examples.append((np.round(q, 2).tolist(), round(z, 2), np.round(qt, 2).tolist()))

print(f"sane {sane}/{args.n} = {sane / args.n:.0%}")
print("bad examples:", bad_examples)
print(f"init |ee_z - z| mean = {np.mean(z_errs):.3f} m")
