import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    desc_dir = get_package_share_directory("workmate_description")
    urdf_path = os.path.join(desc_dir, "urdf", "workmate_4axis_final.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()
    robot_description = robot_description.replace("package://workmate_description/", "file://" + desc_dir + "/")

    rviz_cfg = os.path.join(get_package_share_directory("workmate_rl"), "rviz", "workmate.rviz")

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="workmate_rl",
                executable="policy_node",
                parameters=[{"mode": "sim"}],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_cfg],
                output="screen",
            ),
        ]
    )
