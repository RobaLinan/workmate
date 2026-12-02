import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    desc_dir = get_package_share_directory("workmate_description")
    urdf_path = os.path.join(desc_dir, "urdf", "workmate_4axis_final.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()
    robot_description = robot_description.replace("package://workmate_description/", "file://" + desc_dir + "/")

    rviz_cfg = os.path.join(get_package_share_directory("workmate_rl"), "rviz", "workmate.rviz")

    gaze = LaunchConfiguration("gaze")
    model = LaunchConfiguration("model")
    script = LaunchConfiguration("script")

    return LaunchDescription(
        [
            # 仿真一律隔离在本机独立域，防止与真机（Domain 42）串流——曾发生仿真动真机
            SetEnvironmentVariable("ROS_DOMAIN_ID", "87"),
            SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
            DeclareLaunchArgument(
                "gaze",
                default_value="false",
                description="true: run_gaze --sim（gaze 策略）；false: policy_node 高度策略",
            ),
            DeclareLaunchArgument("model", default_value="", description="ONNX 路径；为空用各自默认模型"),
            DeclareLaunchArgument(
                "script",
                default_value=os.path.expanduser("~/proj/workmate/rl/scripts/run_gaze.py"),
                description="run_gaze.py 路径（gaze=true 时使用）",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="workmate_rl",
                executable="policy_node",
                parameters=[{"mode": "sim"}, {"model_path": model}],
                condition=UnlessCondition(gaze),
                output="screen",
            ),
            ExecuteProcess(
                cmd=["python3", script, "--sim", "--model", model],
                condition=IfCondition(gaze),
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
