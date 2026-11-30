"""估算 STL 网格的体积/质量/盒式惯量（3D 打印件近似）。

用法: python mesh_mass.py mesh1.stl [mesh2.stl ...] [--density 1.27] [--fill 0.4]
"""

from __future__ import annotations

import argparse
import struct
import sys


def read_stl(path: str):
    with open(path, "rb") as f:
        head = f.read(84)
        if len(head) < 84:
            raise ValueError(f"{path}: too small")
        n = struct.unpack("<I", head[80:84])[0]
        body = f.read()
        if len(body) == n * 50:
            tris = []
            off = 0
            for _ in range(n):
                v = struct.unpack("<12fH", body[off : off + 50])
                off += 50
                tris.append(((v[3], v[4], v[5]), (v[6], v[7], v[8]), (v[9], v[10], v[11])))
            return tris
    tris = []
    cur = []
    with open(path, "r", errors="ignore") as f:
        for line in f:
            parts = line.split()
            if len(parts) == 4 and parts[0] == "vertex":
                cur.append(tuple(float(x) for x in parts[1:]))
                if len(cur) == 3:
                    tris.append(tuple(cur))
                    cur = []
    if not tris:
        raise ValueError(f"{path}: not a valid STL")
    return tris


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("meshes", nargs="+")
    p.add_argument("--density", type=float, default=1.27, help="PETG 密度 g/cm^3")
    p.add_argument("--fill", type=float, default=0.4, help="打印实心等效比例")
    args = p.parse_args()

    for path in args.meshes:
        tris = read_stl(path)
        vol = 0.0
        cen = [0.0, 0.0, 0.0]
        lo = [1e9, 1e9, 1e9]
        hi = [-1e9, -1e9, -1e9]
        for a, b, c in tris:
            v = dot(a, cross(b, c)) / 6.0
            vol += v
            for i in range(3):
                cen[i] += v * (a[i] + b[i] + c[i]) / 4.0
            for pt in (a, b, c):
                for i in range(3):
                    lo[i] = min(lo[i], pt[i])
                    hi[i] = max(hi[i], pt[i])
        cen = [c / vol for c in cen]
        vol_cm3 = abs(vol) / 1000.0
        mass_g = vol_cm3 * args.density * args.fill
        dx, dy, dz = [(hi[i] - lo[i]) / 1000.0 for i in range(3)]
        m = mass_g / 1000.0
        ixx = m / 12.0 * (dy * dy + dz * dz)
        iyy = m / 12.0 * (dx * dx + dz * dz)
        izz = m / 12.0 * (dx * dx + dy * dy)
        print(f"{path}")
        print(f"  volume = {vol_cm3:.2f} cm^3, mass = {mass_g:.1f} g (density {args.density}, fill {args.fill})")
        print(f"  bbox = {dx*1000:.1f} x {dy*1000:.1f} x {dz*1000:.1f} mm")
        print(f"  centroid = ({cen[0]:.1f}, {cen[1]:.1f}, {cen[2]:.1f}) mm")
        print(f"  inertia(box) = ixx {ixx:.2e}, iyy {iyy:.2e}, izz {izz:.2e} kg*m^2")


if __name__ == "__main__":
    sys.exit(main())
