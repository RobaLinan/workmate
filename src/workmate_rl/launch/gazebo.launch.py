"""Gazebo 物理仿真：加载机器人 + 位置控制器 + 策略节点。"""

import os
import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = pathlib.Path(get_package_share_directory("workmate_rl"))
    desc_dir = pathlib.Path(get_package_share_directory("workmate_description"))

    urdf = (share / "urdf" / "workmate_gazebo.urdf").read_text()
    if urdf.lstrip().startswith("<?xml"):
        urdf = urdf.split("?>", 1)[1]
    urdf = urdf.replace("package://workmate_description/", str(desc_dir) + "/")
    urdf = urdf.replace("__CONTROLLERS_YAML__", str(share / "config" / "gazebo_controllers.yaml"))
    robot_description = {"robot_description": urdf}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={"world": str(share / "worlds" / "empty.world"), "verbose": "false"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    spawn = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=["-topic", "robot_description", "-entity", "workmate", "-z", "0.0"],
                output="screen",
            )
        ],
    )

    policy = TimerAction(
        period=9.0,
        actions=[
            Node(
                package="workmate_rl",
                executable="policy_node",
                parameters=[{"mode": "gazebo"}],
                output="screen",
            )
        ],
    )

    return LaunchDescription([gazebo, rsp, spawn, policy])
