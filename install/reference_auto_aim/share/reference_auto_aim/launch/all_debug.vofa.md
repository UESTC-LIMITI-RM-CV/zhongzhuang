"""RM 单靶联调，同时启动视觉主进程与 RM27 串口收发节点。"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("shtech_auto_aim")

    return LaunchDescription([
        DeclareLaunchArgument(
            "source",
            default_value="0",
            description="0 selects the Hikvision camera; otherwise use a video file path",
        ),
        DeclareLaunchArgument(
            "serial_device",
            default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        ),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "config_file",
            default_value=share + "/config/vision.cfg",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=share + "/config/ros_params.yaml",
        ),

        # VOFA 所在电脑的 IPv4 地址，留空时关闭 UDP 调试输出。
        DeclareLaunchArgument(
            "vofa_host",
            default_value="",
            description="IPv4 address of the computer running VOFA",
        ),
        DeclareLaunchArgument(
            "vofa_port",
            default_value="20000",
            description="Local UDP port configured in VOFA",
        ),

        # 任一进程退出时结束整组联调，通信节点退出时执行自身的失能处理。
        RegisterEventHandler(OnProcessExit(
            on_exit=[
                EmitEvent(event=Shutdown(reason="all_debug process exited"))
            ],
        )),

        # 由 senddata 从 0x0201 回传发布 PcMcuData 和 RobotData。
        # 启动即发送 robot_mode=2、gimbal_mode=3，底盘字段均为 0。
        # 当前 ENABLE_SHOOTING=false，摩擦轮和发射关闭。
        Node(
            package="senddata",
            executable="senddata",
            output="screen",
            parameters=[{
                "serial_device": ParameterValue(
                    LaunchConfiguration("serial_device"),
                    value_type=str,
                ),
                "vofa_host": ParameterValue(
                    LaunchConfiguration("vofa_host"),
                    value_type=str,
                ),
                "vofa_port": ParameterValue(
                    LaunchConfiguration("vofa_port"),
                    value_type=int,
                ),
            }],
        ),

        # 沿用 ros_params.yaml 的四个工程话题，并由 MCU 反馈提供姿态。
        # /shtech_test/advv_detection、/shtech_test/shoot -> senddata
        # /shtech_test/pc_mcu_data、/shtech_test/robot_data -> 视觉
        # params_file 使用 use_local_imu=false。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                share + "/launch/auto_aim.launch.py"
            ),
            launch_arguments={
                "source": LaunchConfiguration("source"),
                "headless": LaunchConfiguration("headless"),
                "rviz": LaunchConfiguration("rviz"),
                "config_file": LaunchConfiguration("config_file"),
                "params_file": LaunchConfiguration("params_file"),
                "tf_only": "false",
            }.items(),
        ),
    ])