"""生成 Gazebo 专用 URDF：宽限位 ±3.14、固定到世界、原生关节插件。"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET

p = argparse.ArgumentParser()
p.add_argument("src")
p.add_argument("dst")
args = p.parse_args()

tree = ET.parse(args.src)
root = tree.getroot()

world = ET.Element("link", {"name": "world"})
root.insert(0, world)
fixed = ET.SubElement(root, "joint", {"name": "base_fixed", "type": "fixed"})
ET.SubElement(fixed, "parent", {"link": "world"})
ET.SubElement(fixed, "child", {"link": "base_link"})

for joint in root.findall("joint"):
    limit = joint.find("limit")
    if limit is not None and joint.get("type") == "revolute":
        limit.set("lower", "-3.14")
        limit.set("upper", "3.14")

gazebo = ET.SubElement(root, "gazebo")
js = ET.SubElement(
    gazebo,
    "plugin",
    {"filename": "libgazebo_ros_joint_state_publisher.so", "name": "gazebo_ros_joint_state_publisher"},
)
ros = ET.SubElement(js, "ros")
ET.SubElement(ros, "remapping").text = "~/out:=joint_states"
ET.SubElement(js, "update_rate").text = "50"

gazebo2 = ET.SubElement(root, "gazebo")
jpt = ET.SubElement(
    gazebo2,
    "plugin",
    {"filename": "libgazebo_ros_joint_pose_trajectory.so", "name": "gazebo_ros_joint_pose_trajectory"},
)
ros2 = ET.SubElement(jpt, "ros")
ET.SubElement(ros2, "remapping").text = "~/out:=set_joint_trajectory"

tree.write(args.dst, encoding="utf-8", xml_declaration=True)
print(f"wrote {args.dst}")
