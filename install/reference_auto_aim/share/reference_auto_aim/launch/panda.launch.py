"""在 Panda 上启动 IMU、视觉和电控通信。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    vision_share = FindPackageShare("shtech_auto_aim")

    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("fdilink_ahrs"), "launch", "ahrs_driver.launch.py"
            ])
        ),
        launch_arguments={"serial_port": LaunchConfiguration("imu_port")}.items(),
    )

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([vision_share, "launch", "auto_aim.launch.py"])
        ),
        launch_arguments={
            "source": LaunchConfiguration("source"),
            "headless": LaunchConfiguration("headless"),
            "config_file": LaunchConfiguration("config_file"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )

    senddata = Node(
        package="senddata",
        executable="senddata",
        output="screen",
        parameters=[{
            "serial_device": ParameterValue(
                LaunchConfiguration("serial_device"), value_type=str
            ),
            "combined_packet": ParameterValue(
                LaunchConfiguration("combined_packet"), value_type=bool
            ),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("source", description="0 选海康相机，也可传入录像路径"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([vision_share, "config", "vision.cfg"]),
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([vision_share, "config", "ros_params.yaml"]),
        ),
        DeclareLaunchArgument(
            "imu_port",
            default_value=(
                "/dev/serial/by-id/"
                "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0003-if00-port0"
            ),
        ),
        DeclareLaunchArgument(
            "serial_device",
            default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        ),
        DeclareLaunchArgument(
            "combined_packet",
            default_value="false",
            description="用 22 字节 RPL 0x0200 下发目标角、开火许可和当前 IMU 姿态",
        ),
        imu_launch,
        vision_launch,
        senddata,
    ])
