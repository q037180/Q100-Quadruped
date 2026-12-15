"""Q100 四足机器狗 Gazebo Harmonic 全链路仿真：世界 + 生成模型 + 控制器 + 步态。

用法:
  ros2 launch quadruped_bringup simulation.launch.py                 # 纯底盘交互仿真(推荐)
  ros2 launch quadruped_bringup simulation.launch.py sensors:=true   # 全传感器保真模式
  ros2 launch quadruped_bringup simulation.launch.py gait:=trot      # 起立后自动小跑
"""
import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, EnvironmentVariable,
                                  LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory("quadruped_bringup")
    desc_share = get_package_share_directory("quadruped_description")
    bringup_lib = os.path.join(get_package_prefix("quadruped_bringup"),
                               "lib", "quadruped_bringup")
    gait_script = os.path.join(bringup_lib, "quadruped_gait.py")
    state_script = os.path.join(bringup_lib, "q100_state.py")

    world = PathJoinSubstitution(
        [bringup_share, "worlds", LaunchConfiguration("world")])
    controllers = os.path.join(bringup_share, "config", "controllers.yaml")
    bridge_config = os.path.join(bringup_share, "config", "gz_bridge.yaml")

    robot_description = ParameterValue(
        Command([
            "xacro ",
            os.path.join(desc_share, "urdf", "quadruped.urdf.xacro"),
            " sim_gazebo:=true",
            " controllers_file:=", controllers,
            " sensors:=", LaunchConfiguration("sensors"),
        ]),
        value_type=str)

    leg_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["leg_group_controller",
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
        output="screen",
    )

    joint_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
        output="screen",
    )

    # 生成 Q100（腿全伸长 0.432m，留余量离地生成）
    create_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "q100",
                   "-z", "0.45"],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "sensors", default_value="false",
            description="true=加载激光雷达/深度相机/IMU（无 GPU 加速时 RTF 明显下降）；"
                        "false=纯腿组交互仿真。模型本身不变。"),
        DeclareLaunchArgument(
            "gait", default_value="stand",
            description="控制器就绪后自动执行的步态: stand=起立保持 / trot=对角小跑 / none=不起立"),
        DeclareLaunchArgument(
            "headless", default_value="false",
            description="true=只起 Gazebo 服务端不开 GUI（无显示器/SSH 环境验证用）"),
        DeclareLaunchArgument(
            "speed", default_value="0.45",
            description="gait:=trot 时的前进速度 m/s"),
        DeclareLaunchArgument(
            "world", default_value="quadruped.sdf",
            description="世界文件: quadruped.sdf=训练场(含障碍) / "
                        "open_field.sdf=开阔场地(步态标定用)"),

        # gz sim 将 URDF 中的 package:// 转为 model:// 解析，
        # 必须把包含 quadruped_description 的 share 目录加入资源搜索路径，
        # 否则 GUI 只报 "Unable to find file" 而网格全部不可见。
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            [os.path.dirname(desc_share), ":",
             EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")]),

        # 只走回环：虚拟机/NAT 网络下多播不可达，gz transport 会不断打印
        # "Exception sending a multicast message:Network is unreachable" 并拖慢仿真
        SetEnvironmentVariable("GZ_IP", "127.0.0.1"),

        # Gazebo 服务端 + GUI（-r 启动即运行；headless 时只起服务端）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory("ros_gz_sim"),
                             "launch", "gz_sim.launch.py"),
            ]),
            launch_arguments={"gz_args": PythonExpression([
                "'-s -r ", world, "' if '", LaunchConfiguration("headless"),
                "' == 'true' else '-r ", world, "'",
            ])}.items(),
        ),

        # 发布 /robot_description 与 TF
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": True,
                "publish_frequency": 50.0,
            }],
        ),

        # 在 Gazebo 中生成 Q100
        create_entity,

        # 控制器：等实体生成完（gz_ros2_control 把硬件接口注册好）再 spawn。
        # 直接并行起 spawner 时，冷启动/慢机器上会抢在硬件加载前 configure，
        # 报 "Failed to configure controller" 后退出，控制器一直停在 inactive。
        RegisterEventHandler(
            OnProcessExit(
                target_action=create_entity,
                on_exit=[
                    TimerAction(period=3.0, actions=[joint_spawner, leg_spawner]),
                ],
            ),
        ),

        # 传感器桥接
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["--ros-args", "-p", f"config_file:={bridge_config}"],
            output="screen",
        ),

        # 真值位姿 -> /body_pose（无 GPU 时 IMU 传感器不出数，用它做姿态反馈）
        TimerAction(period=6.0, actions=[
            ExecuteProcess(cmd=[sys.executable, state_script],
                           output="screen"),
        ]),

        # 腿控制器 spawner 退出（=已激活）后再起立，避免固定延时在慢机器上抢跑
        RegisterEventHandler(
            OnProcessExit(
                target_action=leg_spawner,
                on_exit=[
                    TimerAction(period=2.0, actions=[
                        ExecuteProcess(
                            cmd=[sys.executable, gait_script,
                                 "--mode", LaunchConfiguration("gait"),
                                 "--speed", LaunchConfiguration("speed")],
                            output="screen",
                        ),
                    ]),
                ],
            ),
        ),
    ])
