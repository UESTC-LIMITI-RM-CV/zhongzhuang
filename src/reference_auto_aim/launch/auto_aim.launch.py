"""Launch the existing vision process using installed assets and an isolated run directory."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_vision(context):
    share = Path(get_package_share_directory("shtech_auto_aim"))
    source = LaunchConfiguration("source").perform(context)
    if source != "0":
        video = Path(source).expanduser().resolve(strict=True)
        if not video.is_file():
            raise ValueError("source must be a video file, or 0 for the camera")
        source = str(video)
    config = Path(LaunchConfiguration("config_file").perform(context)).expanduser()
    params = Path(LaunchConfiguration("params_file").perform(context)).expanduser().resolve(strict=True)
    headless = LaunchConfiguration("headless").perform(context).lower()
    if headless not in ("true", "false"):
        raise ValueError("headless must be true or false")
    angle_plot = LaunchConfiguration("angle_plot").perform(context).lower()
    if angle_plot not in ("", "true", "false"):
        raise ValueError("angle_plot must be empty, true or false")
    tf_only_text = LaunchConfiguration("tf_only").perform(context).lower()
    if tf_only_text not in ("true", "false"):
        raise ValueError("tf_only must be true or false")
    tf_only = tf_only_text == "true"
    ros_overrides = {"tf_only": tf_only}
    if tf_only:
        ros_overrides["publish_tf"] = True
    # 不修改安装文件或原配置。每次运行生成自己的配置与日志目录。
    log_root = Path.home() / ".ros" / "shtech_auto_aim"
    log_root.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="run_", dir=log_root))
    lines = []
    has_angle_plot_key = False
    for line in config.read_text().splitlines():
        if "=" in line and not line.lstrip().startswith("#"):
            key, value = line.split("=", 1)
            key = key.strip()
            value = value.split("#", 1)[0].strip()
            if key == "source":
                line = "source=" + source
            elif key == "port":
                line = "port=ROS2"
            elif key in ("model", "camera_para", "planner_para"):
                # 配置里的相对资源路径以包的 share 目录为基准。
                path = Path(value)
                line = key + "=" + str(path if path.is_absolute() else share / path)
            elif key == "angle_plot_show_image":
                has_angle_plot_key = True
                line = key + "=" + ("false" if headless == "true" else angle_plot or value)
            elif headless == "true" and ("show_image" in key or "adjust" in key):
                line = key + "=false"
        lines.append(line)
    if not has_angle_plot_key:
        lines.append("angle_plot_show_image=" + ("false" if headless == "true" else angle_plot or "false"))
    runtime_config = run / "launch.cfg"
    runtime_config.write_text("\n".join(lines) + "\n")
    nodes = [Node(
        package="shtech_auto_aim", executable="auto-aim", name="shtech_ros_adapter",
        parameters=[str(params), ros_overrides], output="screen", cwd=str(run),
        additional_env={"SHTECH_AUTO_AIM_CONFIG": str(runtime_config)},
    )]
    rviz = LaunchConfiguration("rviz").perform(context).lower()
    if rviz not in ("true", "false"):
        raise ValueError("rviz must be true or false")
    if rviz == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="screen",
                          arguments=["-d", str(share / "config/tf.rviz")]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("shtech_auto_aim"))
    return LaunchDescription([
        # source 必填；不会在用户没有选择时自动打开物理相机。
        DeclareLaunchArgument("source", description="Absolute video path, or 0 for the Hikvision camera"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("angle_plot", default_value="", description="Yaw/pitch curves true/false; empty uses config"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("tf_only", default_value="false",
                              description="Fixed zero attitude TF view; disable control output and feedback inputs"),
        DeclareLaunchArgument("config_file", default_value=str(share / "config/vision.cfg")),
        DeclareLaunchArgument("params_file", default_value=str(share / "config/ros_params.yaml")),
        OpaqueFunction(function=start_vision),
    ])
