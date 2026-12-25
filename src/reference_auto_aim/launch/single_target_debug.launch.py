"""整机单靶联调：启动 Panda 节点，并提供临时电控反馈。"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 在工作空间根目录执行，对应原命令中的 $PWD/src/.../config。
    config_dir = Path.cwd() / "src/auto_aim_ros2/shtech_auto_aim/config"

    # 复用 IMU、视觉和 senddata 的总启动文件。
    panda_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("shtech_auto_aim"), "launch", "panda.launch.py"
            ])
        ),
        launch_arguments={
            "source": LaunchConfiguration("source"),
            "headless": LaunchConfiguration("headless"),
            "combined_packet": LaunchConfiguration("combined_packet"),
            "config_file": str(config_dir / "vision.cfg"),
            "params_file": str(config_dir / "ros_params.yaml"),
        }.items(),
    )

    # 持续提供测试弹速和自瞄模式，姿态由本机 IMU 提供。
    mcu_feedback = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub", "-r", "20",
            "/shtech_test/pc_mcu_data", "shtech_ros_interfaces/msg/PcMcuData",
            "{shoot_speed: 14.0, autoaim_mode: 1}",
        ],
        output={"stdout": "log", "stderr": "screen"},
    )

    # 测试己方编号固定为 103，视觉选择红色敌靶。
    robot_feedback = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub", "-r", "2",
            "/shtech_test/robot_data", "shtech_ros_interfaces/msg/RobotData",
            "{robot_id: 103}",
        ],
        output={"stdout": "log", "stderr": "screen"},
    )

    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="0"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("combined_packet", default_value="true"),
        # 公共参数由 panda.launch.py 读取，包括配置路径和串口路径。
        panda_launch,
        mcu_feedback,
        robot_feedback,
    ])
