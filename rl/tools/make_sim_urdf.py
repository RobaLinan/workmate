"""从 ROS URDF 生成 Isaac Sim 专用 URDF（放宽关节限位到固件范围）。"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET

p = argparse.ArgumentParser()
p.add_argument("src")
p.add_argument("dst")
p.add_argument("--limit", type=float, default=3.14)
args = p.parse_args()

tree = ET.parse(args.src)
root = tree.getroot()
for joint in root.findall("joint"):
    limit = joint.find("limit")
    if limit is not None and joint.get("type") == "revolute":
        limit.set("lower", str(-args.limit))
        limit.set("upper", str(args.limit))
for mesh in root.iter("mesh"):
    mesh.set("filename", mesh.get("filename", "").replace("package://workmate_description/", ""))

tree.write(args.dst, encoding="utf-8", xml_declaration=True)
print(f"wrote {args.dst}")
