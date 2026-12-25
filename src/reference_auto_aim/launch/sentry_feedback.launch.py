"""Start MCU feedback and a vision preview using separate command topics."""

from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PANDA_WORKSPACE = Path("/home/latte/work_space/xm_shaobing")
PANDA_CONFIG = PANDA_WORKSPACE / "src/auto_aim_ros2/shtech_auto_aim/config"
MCU_SERIAL = "/dev/serial/by-id/usb-Horco_Horco_CMSIS-DAP_a7fbeb52-if02"


def start_feedback(context):
    for package in ("shtech_auto_aim", "senddata"):
        actual_prefix = Path(get_package_prefix(package)).resolve()
        expected_prefix = (PANDA_WORKSPACE / "install" / package).resolve()
        if actual_prefix != expected_prefix:
            raise RuntimeError(
                f"{package} loaded from {actual_prefix}; expected {expected_prefix}. "
                "Rebuild and source /home/latte/work_space/xm_shaobing/install/local_setup.bash "
                "in a clean ROS environment."
            )
    share = Path(get_package_share_directory("shtech_auto_aim"))
    params_path = Path(LaunchConfiguration("params_file").perform(context)).expanduser()
    parameters = yaml.safe_load(params_path.read_text())
    if not isinstance(parameters, dict):
        raise ValueError("params_file must contain the shtech_ros_adapter ROS parameters")
    node_params = parameters.get("shtech_ros_adapter", {}).get("ros__parameters")
    if not isinstance(node_params, dict):
        raise ValueError("params_file must contain shtech_ros_adapter.ros__parameters")
    node_params.update({
        "use_local_imu": False,
        "publish_tf": True,
        "mcu_topic": "/shtech_test/pc_mcu_data",
        "robot_topic": "/shtech_test/robot_data",
        "command_topic": "/sentry_feedback_debug/aim_preview",
        "shoot_topic": "/sentry_feedback_debug/shoot_preview",
    })
    run_root = Path.home() / ".ros" / "shtech_auto_aim"
    run_root.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="feedback_", dir=run_root))
    feedback_params = run / "ros_params.yaml"
    feedback_params.write_text(yaml.safe_dump(parameters, sort_keys=False))

    bridge = Node(
        package="senddata", executable="senddata", name="sentry_feedback_bridge",
        output="screen",
        parameters=[{"serial_device": LaunchConfiguration("serial_device")}],
        # Keep the existing bridge's command subscribers disconnected from vision.
        remappings=[
            ("/shtech_test/advv_detection", "/sentry_feedback_debug/unused_command"),
            ("/shtech_test/shoot", "/sentry_feedback_debug/unused_fire"),
        ],
    )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch" / "auto_aim.launch.py")),
        launch_arguments={
            "source": LaunchConfiguration("source"),
            "headless": LaunchConfiguration("headless"),
            "rviz": LaunchConfiguration("rviz"),
            "config_file": LaunchConfiguration("config_file"),
            "params_file": str(feedback_params),
            "tf_only": "false",
        }.items(),
    )
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason="MCU feedback bridge exited"))],
        )),
        bridge,
        vision,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", description="0 for Hikvision, or a video path"),
        DeclareLaunchArgument("serial_device", default_value=MCU_SERIAL),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("config_file", default_value=str(PANDA_CONFIG / "vision.cfg")),
        DeclareLaunchArgument("params_file", default_value=str(PANDA_CONFIG / "ros_params.yaml")),
        OpaqueFunction(function=start_feedback),
    ])
