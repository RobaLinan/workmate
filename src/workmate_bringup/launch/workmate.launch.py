import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return file.read()
    except EnvironmentError:
        return None

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    moveit_config_path = get_package_share_directory('workmate_moveit_config')

    #包含 MoveIt 的 demo.launch.py，关闭 rviz
    # moveit_demo = IncludeLaunchDescription(
        # PythonLaunchDescriptionSource(
            # os.path.join(moveit_config_path, 'launch', 'demo.launch.py')
        # ),
        # launch_arguments={
            # 'use_rviz': 'false',
            # 'use_sim_time': 'false'
        # }.items()
    # )

    moveit_config_path = get_package_share_directory('workmate_moveit_config')

    # 1. 动态编译 XACRO 文件（缝合 URDF 和 ros2_control）
    xacro_file = os.path.join(moveit_config_path, 'config', 'workmate_4axis_final.urdf.xacro')
    robot_description_content = Command(['xacro ', xacro_file])
    robot_description = {'robot_description': robot_description_content}

    # 2. 读取 SRDF 文件（这个是纯文本，直接读即可）
    srdf_file = os.path.join(moveit_config_path, 'config', 'workmate_4axis_final.srdf')
    with open(srdf_file, 'r') as f:
        semantic_content = f.read()
    robot_description_semantic = {'robot_description_semantic': semantic_content}

    # 3. 读取 4 轴逆解配置
    kinematics_yaml = load_yaml('workmate_moveit_config', 'config/kinematics.yaml')
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # 4. 组装 Servo 节点 (终极清爽版)
    # 第一步：把刚才纯净的 YAML 读取成一个 Python 字典
    servo_yaml = load_yaml('workmate_moveit_config', 'config/servo_config.yaml')
    # 第二步：在 Python 层面直接给它套上官方强制要求的唯一前缀
    servo_params = {'moveit_servo': servo_yaml} 

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_node',
        parameters=[
            servo_params,  # 👈 抛弃路径，直接把处理好的终极字典扔进去！
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ],
        output='screen',
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description] # 把上面解析好的 URDF 喂给它
    )

	# 找到你的控制器配置文件
    ros2_controllers_path = os.path.join(moveit_config_path, 'config', 'ros2_controllers.yaml')

    # 1. 启动 Controller Manager (控制器的核心管家)
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, ros2_controllers_path],
        output='screen',
    )

    # 2. 唤醒 joint_state_broadcaster (负责把关节状态发布出去)
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    # 3. 唤醒 arm_controller (👉 这个就是一直连不上的 Action Server！)
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager'],
    )

    expression_node = Node(
        package='robot_expression',
        executable='expression_node',
        name='expression_node',
        # 如果你的板子没有外接屏幕，或者在 SSH 下运行，可能需要配置环境变量
        # env={'DISPLAY': ':0'},
        output='screen',
        # 显示时序就绪晚于本节点启动时会 BadRRCrtc 退出，崩溃后自动重拉
        respawn=True,
        respawn_delay=3.0,
    )

    return LaunchDescription([
        # 1. MoveIt 核心动力学栈
        # moveit_demo,
        # servo_node,
        rsp_node,
		#ros2_control_node,
        #joint_state_broadcaster_spawner,
        #arm_controller_spawner,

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
            parameters=[{'vad_threshold': 1000000.0}]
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

        # 5.5 【眼】常驻视觉检测：人脸 → /person_detection_2d；猫(YOLO COCO 15) → /cat_detection_2d
        #     控制权归 run_gaze.py（唯一手臂控制者），检测节点只发 2D 点
        #     人脸 = RetinaFace(NPU, 5 点关键点, z=瞳距px)
        Node(
            package='npu_tracker_node',
            executable='face_retina_node',
            name='face_retina_node',
            parameters=[{'output_topic': '/person_detection_2d'}],
            output='screen',
        ),
        Node(
            package='npu_tracker_node',
            executable='npu_tracker_node',
            name='cat_detector_node',
            parameters=[{'target_class_id': 15.0, 'output_topic': '/cat_detection_2d'}],
            output='screen',
        ),

        # 5.6 【认领】人脸认领 Web 页面（陌生人自动拍照 → http://<机器人>:8765/ 输入姓名入库）
        Node(
            package='workmate_control',
            executable='face_id_web',
            name='face_id_web_node',
            parameters=[{'port': 8765, 'faces_dir': '~/.workmate_faces'}],
            output='screen',
        ),

        # 5.7 【问好】人脸出现语音：认识的人“你好，xxx”，陌生人“你好，你是谁啊？”（TTS 缓存本地）
        Node(
            package='workmate_control',
            executable='face_greeter',
            name='face_greeter_node',
            output='screen',
        ),

        # 6. 脸
        expression_node,

        # 7. 高度控制：height.py 已弃用，改由 workmate_rl/policy_node（run 模式）按需启动

        #8. 唤醒词
        Node(
            package='workmate_control',
            executable='wakeword_node',
            name='wakeword_node',
            output = 'screen',
        ),

        #8.5 简单控制：唤醒词 → 开追踪 + 表情，60 秒超时自动关
        Node(
            package='workmate_control',
            executable='simple_control',
            name='simple_control_node',
            output = 'screen',
        ),

        # 9. 自动跟随：npu_tracker 已从 bringup 移除（会抢 joint1，与 RL 策略冲突）

        #10. 语音管道
        Node(
            package='workmate_control',
            executable='command_record_node',
            name='command_record_node',
            output = 'screen',
        ),

        #11. 语音识别（Home Assistant Cloud STT）
        Node(
            package='workmate_control',
            executable='asr_node',
            name='asr_node',
            output = 'screen',
        ),

        #12. LLM 意图路由 + 动作执行（DeepSeek tool calling + HA TTS）
        Node(
            package='workmate_control',
            executable='voice_router',
            name='voice_router',
            output = 'screen',
        ),
    ])
