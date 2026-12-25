"""Run only the reference algorithm with the original project's topic boundary."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _load_runtime_config():
    module_path = Path(__file__).with_name("runtime_config.py")
    spec = importlib.util.spec_from_file_location("reference_runtime_config", module_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {module_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_RUNTIME_CONFIG = _load_runtime_config()


def _project_workspace() -> Path:
    """Locate version2 from the installed package prefix."""
    installed_share = Path(get_package_share_directory("reference_auto_aim")).resolve()
    # <version2>/install/reference_auto_aim/share/reference_auto_aim
    candidates = [
        parent for parent in installed_share.parents
        if (parent / "src/bringup/config/calib.yaml").is_file()
    ]
    if not candidates:
        raise RuntimeError(
            f"cannot locate original project sources above {installed_share}")
    return candidates[0]


WORKSPACE = _project_workspace()


def _launch(context, *args, **kwargs):
    reference_root = Path(get_package_share_directory("reference_auto_aim"))
    calibration_file = Path(LaunchConfiguration("calibration_file").perform(context))
    detector_file = Path(LaunchConfiguration("detector_file").perform(context))
    source = LaunchConfiguration("source").perform(context)
    debug_text = LaunchConfiguration("debug").perform(context).lower()
    debug = debug_text in {"1", "true", "yes", "on"}

    vision_file, camera_file = _RUNTIME_CONFIG.prepare_runtime(
        calibration_file=calibration_file,
        detector_file=detector_file,
        reference_root=reference_root,
        source=source,
        run_root=Path("/home/amov/.ros/reference_auto_aim"),
        debug=debug,
    )
    print(f"[reference_auto_aim] runtime vision: {vision_file}")
    print(f"[reference_auto_aim] original calibration converted at runtime: {camera_file}")

    parameters = {
        "feedback_topic": LaunchConfiguration("feedback_topic").perform(context),
        "fire_topic": LaunchConfiguration("fire_topic").perform(context),
        "enemy_color": LaunchConfiguration("enemy_color").perform(context),
        "bullet_speed": float(LaunchConfiguration("bullet_speed").perform(context)),
        "idle_yaw": float(LaunchConfiguration("idle_yaw").perform(context)),
        "idle_pitch": float(LaunchConfiguration("idle_pitch").perform(context)),
        "command_timeout_s": float(
            LaunchConfiguration("command_timeout_s").perform(context)),
        "feedback_timeout_s": float(
            LaunchConfiguration("feedback_timeout_s").perform(context)),
    }
    return [
        SetEnvironmentVariable("SHTECH_AUTO_AIM_CONFIG", str(vision_file)),
        Node(
            package="reference_auto_aim",
            executable="reference-aim",
            name="reference_aim_topic_bridge",
            output="screen",
            emulate_tty=True,
            parameters=[parameters],
        ),
    ]


def generate_launch_description():
    calibration_default = str(WORKSPACE / "src/bringup/config/calib.yaml")
    detector_default = str(
        WORKSPACE / "src/rm_auto_aim/armor_detector/config/detector.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "calibration_file", default_value=calibration_default,
                description="Original project's sole calibration source"),
            DeclareLaunchArgument(
                "detector_file", default_value=detector_default,
                description="Original camera/exposure configuration"),
            DeclareLaunchArgument(
                "source", default_value="0",
                description="0 for the Hikvision camera, otherwise an absolute video path"),
            DeclareLaunchArgument("debug", default_value="false"),
            DeclareLaunchArgument("enemy_color", default_value="red"),
            DeclareLaunchArgument("bullet_speed", default_value="12.2"),
            DeclareLaunchArgument("feedback_topic", default_value="/gimbal_feedback"),
            DeclareLaunchArgument("fire_topic", default_value="/fire_command"),
            DeclareLaunchArgument("idle_yaw", default_value="0.0"),
            DeclareLaunchArgument("idle_pitch", default_value="0.0"),
            DeclareLaunchArgument("command_timeout_s", default_value="0.15"),
            DeclareLaunchArgument("feedback_timeout_s", default_value="0.15"),
            OpaqueFunction(function=_launch),
        ]
    )
