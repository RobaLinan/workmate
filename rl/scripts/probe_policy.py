"""探针：固定关节状态，改变目标高度，观察策略输出是否响应。"""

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
p.add_argument("--q", default="0,2.1,-0.35,-1.75")
args = p.parse_args()

meta = json.load(open(str(args.onnx).replace(".onnx", ".json")))
lim = np.asarray(meta["action_limit"], np.float32)
off = np.asarray(meta.get("action_offset", [0.0] * 4), np.float32)
sess = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])
q = np.asarray([float(v) for v in args.q.split(",")], np.float32)
qd = np.zeros(4, np.float32)
ee = fk(q)
print(f"q={q.tolist()} ee={np.round(ee, 3).tolist()} action_limit={lim.tolist()}")
for z in (0.10, 0.15, 0.20, 0.25, 0.29):
    tgt = np.array([0.18, 0.0, z], np.float32)
    obs = np.concatenate([q, qd, ee.astype(np.float32), tgt])[None]
    a = sess.run(None, {"obs": obs})[0][0]
    print(f"target_z={z:.2f} -> a={np.round(a, 2).tolist()}  q_tgt={np.round(off + np.clip(a,-1,1)*lim, 2).tolist()}")
