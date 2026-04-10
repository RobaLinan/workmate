import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # 1. 绝对路径硬编码（防暴毙，直接指向你的测试目录）
    base_path = '/home/firefly/workmate_ws/config'
    urdf_file = os.path.join(base_path, 'urdf', 'workmate.urdf')
    controller_config = os.path.join(base_path, 'workmate_controllers.yaml')

    # 读取 URDF 文件内容
    with open(urdf_file, 'r') as infp:
        robot_description_content = infp.read()
    robot_description = {'robot_description': robot_description_content}

    # ================= 节点定义 =================

    # 2. 状态发布者 (Robot State Publisher)
    # 作用：读取 URDF，并向全网广播所有 link 的 tf 坐标变换树
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description]
    )

    # 3. 核心大脑：Controller Manager (ros2_control)
    # 作用：加载 topic_based_ros2_control 硬件插件，并读取 controllers.yaml 配置
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_config],
        output='both',
    )

    # 4. 催生员 A：状态广播器 Spawner
    # 作用：激活 joint_state_broadcaster，让它开始工作
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # 5. 催生员 B：轨迹控制器 Spawner
    # 作用：激活 workmate_arm_controller，准备接收 MoveIt2 的轨迹指令
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["workmate_arm_controller", "--controller-manager", "/controller_manager"],
    )

    # 6. RViz2 可视化 (可选，直接拉起方便看效果)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        # 启动时最好带上配置，这里暂不带配置，启动后手动 add RobotModel
    )

    # ================= 启动编排 =================
    # 必须等 Controller Manager 彻底启动后，再 spawn 控制器，否则会报错
    delay_jsb_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=rsp_node,  # 只要 rsp 不退，这里其实可以用 Timer 延时更简单
            on_exit=[],
        )
    )

    return LaunchDescription([
        rsp_node,
        control_node,
        # rviz_node,
        # 延迟 2 秒启动控制器，给 Manager 加载硬件接口的时间
        TimerAction(period=2.0, actions=[jsb_spawner]),
        TimerAction(period=4.0, actions=[arm_controller_spawner]),
    ])
