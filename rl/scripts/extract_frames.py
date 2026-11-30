"""从 mp4 抽帧成 png（容器内用）。

用法: python extract_frames.py <video.mp4> <输出前缀> [0.1,0.5,0.9]
"""

from __future__ import annotations

import sys

import imageio.v2 as iio

path, prefix = sys.argv[1], sys.argv[2]
ratios = [float(x) for x in (sys.argv[3].split(",") if len(sys.argv) > 3 else ["0.1", "0.5", "0.9"])]

reader = iio.get_reader(path)
n = reader.count_frames()
print(f"frames={n}")
for ratio in ratios:
    idx = min(n - 1, max(0, int(n * ratio)))
    out = f"{prefix}_{int(ratio * 100):02d}.png"
    iio.imwrite(out, reader.get_data(idx))
    print(f"wrote {out} (frame {idx})")
