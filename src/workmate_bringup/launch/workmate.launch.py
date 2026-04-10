import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

def generate_launch_description():
    # 获取 moveit_config 包的路径
    moveit_config_path = get_package_share_directory('workmate_moveit_config')
    
    # 包含 MoveIt 的 demo.launch.py，但关闭 rviz
    moveit_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_config_path, 'launch', 'demo.launch.py')
        ),
        launch_arguments={
            'use_rviz': 'false',  # 👑 核心：禁用 RViz 界面
            'use_sim_time': 'false'
        }.items()
    )


    return LaunchDescription([
        # 1. MoveIt 核心动力学栈
        moveit_demo,

        # 2. 【眼】摄像头节点
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='camera_node',
            parameters=[{
                'video_device': '/dev/v4l/by-id/usb-Generic_USB_Camera2_200901010001-video-index0',
                'image_size': [640, 480],
                'output_encoding': 'yuv422_yuy2',
                'io_method': 'mmap',
            }]
        ),

        # 3. 【耳】XVF3800 控制节点
        Node(
            package='xvf3800_ros2',
            executable='xvf_control_node',
            name='xvf_spatial_node',
            parameters=[{'vad_threshold': 500000.0}]
        ),

        # 4. 【听】音频流节点
        Node(
            package='workmate_control',
            executable='audio_stream',
            name='audio_stream_node',
        ),

        # 5. 【桥】神经桥梁 (连接 MoveIt 和 ESP32)
        Node(
            package='workmate_control',
            executable='robot_bridge',
            name='robot_bridge',
        ),
    ])
