# =============================================================================
# shtech_core.launch.py
#
# 目的：用参考工程（shtech_auto_aim）的核心跟踪算法替换原 armor_tracker，
#       同时**不改动**识别（armor_detector / pnp_solver）、坐标链（transform）、
#       参数包（bringup）和 ROS2 发送适配（sendmsg -> /fire_command）。
#
# 做法：本文件是 bringup/launch/full_system.launch.py 的复制，唯一改动是把
#       armor_tracker 节点换成 shtech_core/shtech_tracker。之所以复制而不是改
#       bringup，是为了不破坏现有链路、可以随时 A/B：
#         ros2 launch bringup     full_system.launch.py   # 原实现
#         ros2 launch shtech_core shtech_core.launch.py   # 参考工程核心
#
# 参数、节点顺序、topic remap 与 full_system.launch.py 完全一致。
# =============================================================================
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    image_source = LaunchConfiguration("image_source")
    image_topic = LaunchConfiguration("image_topic")
    debug = LaunchConfiguration("debug")

    score_threshold = LaunchConfiguration("score_threshold")
    nms_threshold = LaunchConfiguration("nms_threshold")
    enable_refine = LaunchConfiguration("enable_refine")

    target_frame = LaunchConfiguration("target_frame")
    tracker_armors_num = LaunchConfiguration("tracker_armors_num")
    min_armor_distance = LaunchConfiguration("min_armor_distance")
    target_switch_cooldown = LaunchConfiguration("target_switch_cooldown")
    bullet_speed = LaunchConfiguration("bullet_speed")
    serial_delay = LaunchConfiguration("serial_delay")
    gimbal_delay = LaunchConfiguration("gimbal_delay")
    fire_delay = LaunchConfiguration("fire_delay")
    send_rate = LaunchConfiguration("send_rate")
    idle_yaw = LaunchConfiguration("idle_yaw")
    idle_pitch = LaunchConfiguration("idle_pitch")
    aim_rate = LaunchConfiguration("aim_rate")
    max_yaw_rate = LaunchConfiguration("max_yaw_rate")
    max_pitch_rate = LaunchConfiguration("max_pitch_rate")
    max_yaw_acceleration = LaunchConfiguration("max_yaw_acceleration")
    max_pitch_acceleration = LaunchConfiguration("max_pitch_acceleration")

    detector_config = PathJoinSubstitution(
        [
            FindPackageShare("armor_detector"),
            "config",
            "detector.yaml",
        ]
    )

    # 标定参数总表：内参、外参、符号、枪口、frame 名都从这里来。
    # 按节点名分段，同一个文件喂给多个节点，各取自己那段。
    calib_config = PathJoinSubstitution(
        [
            FindPackageShare("bringup"),
            "config",
            "calib.yaml",
        ]
    )

    camera_config = PathJoinSubstitution(
        [
            FindPackageShare("shtech_core"),
            "config",
            "camera.yml",
        ]
    )

    detector_parameters = [
        detector_config,
        calib_config,
        {
            "image_source": image_source,
            "image_topic": image_topic,
            "debug": ParameterValue(debug, value_type=bool),
            "score_threshold": ParameterValue(score_threshold, value_type=float),
            "nms_threshold": ParameterValue(nms_threshold, value_type=float),
            "enable_refine": ParameterValue(enable_refine, value_type=bool),
        },
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_source",
                default_value="camera",
                description="camera = use HIK MVS SDK; topic = subscribe image_topic",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/image_raw",
                description="Image topic used when image_source:=topic",
            ),
            DeclareLaunchArgument(
                "debug",
                default_value="false",
                description="Publish result image and start debug viewer",
            ),
            DeclareLaunchArgument(
                "score_threshold",
                default_value="0.5",
                description="Armor detection confidence threshold",
            ),
            DeclareLaunchArgument(
                "nms_threshold",
                default_value="0.3",
                description="Armor detection NMS IoU threshold",
            ),
            DeclareLaunchArgument(
                "enable_refine",
                default_value="true",
                description="Enable classical corner refinement",
            ),
            DeclareLaunchArgument(
                "target_frame",
                default_value="odom",
                description="Tracker target frame",
            ),
            # shtech_core 的 Tracker 自带 4 板几何模型，不再使用 fixed_armors_num；
            # 这个参数保留是为了让 launch 命令行保持兼容（传了也不会报错）。
            DeclareLaunchArgument(
                "tracker_armors_num",
                default_value="0",
                description="(unused by shtech_core, kept for CLI compatibility)",
            ),
            DeclareLaunchArgument(
                "min_armor_distance",
                default_value="1.0",
                description="Reject armor observations closer than this distance in meters",
            ),
            DeclareLaunchArgument(
                "target_switch_cooldown",
                default_value="0.6",
                description="Minimum seconds after losing a target before switching to another",
            ),
            DeclareLaunchArgument(
                "bullet_speed",
                default_value="14.0",
                description="Bullet speed in m/s",
            ),
            DeclareLaunchArgument(
                "serial_delay",
                default_value="0.0",
                description="Serial and bus delay in seconds",
            ),
            DeclareLaunchArgument(
                "gimbal_delay",
                default_value="0.0",
                description="Gimbal mechanical response delay in seconds",
            ),
            DeclareLaunchArgument(
                "fire_delay",
                default_value="0.0",
                description="Firing mechanism delay in seconds",
            ),
            DeclareLaunchArgument(
                "send_rate",
                default_value="100.0",
                description="FireCommand output rate in Hz",
            ),
            DeclareLaunchArgument(
                "idle_yaw",
                default_value="0.0",
                description="Yaw target sent continuously when no valid aim exists, in radians",
            ),
            DeclareLaunchArgument(
                "idle_pitch",
                default_value="0.0",
                description="Pitch target sent continuously when no valid aim exists, in radians",
            ),
            DeclareLaunchArgument(
                "aim_rate",
                default_value="100.0",
                description="Aim command recompute rate in Hz",
            ),
            DeclareLaunchArgument(
                "max_yaw_rate",
                default_value="12.0",
                description="Maximum yaw command rate in rad/s",
            ),
            DeclareLaunchArgument(
                "max_pitch_rate",
                default_value="8.0",
                description="Maximum pitch command rate in rad/s",
            ),
            DeclareLaunchArgument(
                "max_yaw_acceleration",
                default_value="50.0",
                description="Maximum yaw command acceleration in rad/s^2",
            ),
            DeclareLaunchArgument(
                "max_pitch_acceleration",
                default_value="100.0",
                description="Maximum pitch command acceleration in rad/s^2",
            ),

            Node(
                package="armor_detector",
                executable="armor_detector_node",
                name="armor_detector",
                output="screen",
                parameters=detector_parameters,
            ),
            Node(
                package="transform",
                executable="get_globalAngle",
                name="get_global_angle",
                output="screen",
                parameters=[calib_config],
            ),
            # ===== 参考工程原版中间层 =====
            # 识别只提供 2D 角点；本节点内部使用参考 CoordTransformer 完成
            # PnP、姿态坐标变换、3 Tracker、固定目标选择、Planner 和 tinyMPC。
            Node(
                package="shtech_core",
                executable="shtech_tracker",
                name="shtech_tracker",
                output="screen",
                parameters=[
                    {
                        "target_frame": target_frame,
                        "max_armor_distance": 4.5,
                        "min_armor_distance": ParameterValue(
                            min_armor_distance,
                            value_type=float,
                        ),
                        "target_switch_cooldown": ParameterValue(
                            target_switch_cooldown,
                            value_type=float,
                        ),
                        "max_armor_height": 1.5,
                        "max_yaw_camera": 0.85,
                        "camera_param": camera_config,
                        "attitude_topic": "/gimbal_feedback",
                        "temp_lost_time": 0.40,
                        "reset_after_gap": 0.30,
                        "bullet_speed": ParameterValue(bullet_speed, value_type=float),
                        "aim_rate": ParameterValue(aim_rate, value_type=float),
                        "planner.max_yaw_acc": ParameterValue(
                            max_yaw_acceleration,
                            value_type=float,
                        ),
                        "planner.max_pitch_acc": ParameterValue(
                            max_pitch_acceleration,
                            value_type=float,
                        ),
                        "serial_delay": ParameterValue(serial_delay, value_type=float),
                        "gimbal_delay": ParameterValue(gimbal_delay, value_type=float),
                        "fire_delay": ParameterValue(fire_delay, value_type=float),
                        # CPU 检测实测约 6-7 Hz，单帧间隔可达约 0.19 s。
                        # 窗口必须覆盖检测周期，否则 100 Hz 规划器会反复判定目标过期。
                        "max_target_age": 0.30,
                    },
                ],
            ),
            Node(
                package="aim_solver",
                executable="fire_control",
                name="fire_control",
                output="screen",
                parameters=[calib_config],
            ),
            Node(
                package="sendmsg",
                executable="sendmsg",
                name="sendmsg",
                output="screen",
                parameters=[
                    {
                        "publish_rate_hz": ParameterValue(send_rate, value_type=float),
                        "idle_yaw": ParameterValue(idle_yaw, value_type=float),
                        "idle_pitch": ParameterValue(idle_pitch, value_type=float),
                    }
                ],
            ),
            Node(
                package="vision",
                executable="armor_debug_view",
                name="armor_debug_view",
                output="screen",
                parameters=[
                    {
                        "image_topic": "/detector/result_img",
                        "compressed_image_topic": "/detector/result_img/compressed",
                        "use_compressed_image": True,
                        "draw_armors": False,
                    }
                ],
                condition=IfCondition(debug),
            ),
        ]
    )
