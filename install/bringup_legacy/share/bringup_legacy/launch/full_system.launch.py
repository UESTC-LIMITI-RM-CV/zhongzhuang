"""
Legacy auto-aim chain kept for rollback and A/B testing.

This is the previous armor_tracker + choose_Armor + aim_command pipeline.
The default bringup/full_system.launch.py now starts the shtech_core chain.
"""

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
    bullet_speed = LaunchConfiguration("bullet_speed")
    serial_delay = LaunchConfiguration("serial_delay")
    gimbal_delay = LaunchConfiguration("gimbal_delay")
    fire_delay = LaunchConfiguration("fire_delay")
    send_rate = LaunchConfiguration("send_rate")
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

    imu_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("fdilink_ahrs"),
                    "launch",
                    "ahrs_driver.launch.py",
                ]
            )
        )
    )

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
            DeclareLaunchArgument(
                "tracker_armors_num",
                default_value="0",
                description=(
                    "Armors model: 0=auto prior (outpost 3, others 4), "
                    "1=single armor, 2/3/4=forced"
                ),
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
                default_value="80.0",
                description="Maximum yaw command acceleration in rad/s^2",
            ),
            DeclareLaunchArgument(
                "max_pitch_acceleration",
                default_value="80.0",
                description="Maximum pitch command acceleration in rad/s^2",
            ),

            imu_driver,

            Node(
                package="transform",
                executable="imu_angle_bridge",
                name="imu_angle_bridge",
                output="screen",
                parameters=[calib_config],
            ),
            Node(
                package="armor_detector",
                executable="armor_detector_node",
                name="armor_detector",
                output="screen",
                parameters=detector_parameters,
            ),
            Node(
                package="armor_detector",
                executable="pnp_solver_node",
                name="pnp_solver",
                output="screen",
                parameters=[calib_config],
            ),
            Node(
                package="transform",
                executable="get_globalAngle",
                name="get_global_angle",
                output="screen",
            ),
            Node(
                package="transform",
                executable="publish_tf",
                name="publish_tf",
                output="screen",
                parameters=[calib_config],
            ),
            Node(
                package="armor_tracker",
                executable="armor_tracker_node",
                name="armor_tracker",
                output="screen",
                parameters=[
                    calib_config,
                    {
                        "target_frame": target_frame,
                        "tracker.fixed_armors_num": ParameterValue(
                            tracker_armors_num,
                            value_type=int,
                        ),
                    },
                ],
            ),
            Node(
                package="aim_solver",
                executable="choose_Armor",
                name="choose_Armor",
                output="screen",
                parameters=[calib_config],
            ),
            Node(
                package="aim_solver",
                executable="choose_Armor_marker",
                name="choose_Armor_marker",
                output="screen",
                condition=IfCondition(debug),
            ),
            Node(
                package="aim_solver",
                executable="aim_command",
                name="aim_command",
                output="screen",
                parameters=[
                    calib_config,
                    {
                        "bullet_speed": ParameterValue(bullet_speed, value_type=float),
                        "serial_delay": ParameterValue(serial_delay, value_type=float),
                        "gimbal_delay": ParameterValue(gimbal_delay, value_type=float),
                        "fire_delay": ParameterValue(fire_delay, value_type=float),
                        "publish_rate_hz": ParameterValue(aim_rate, value_type=float),
                        "max_yaw_rate": ParameterValue(max_yaw_rate, value_type=float),
                        "max_pitch_rate": ParameterValue(max_pitch_rate, value_type=float),
                        "max_yaw_acceleration": ParameterValue(
                            max_yaw_acceleration,
                            value_type=float,
                        ),
                        "max_pitch_acceleration": ParameterValue(
                            max_pitch_acceleration,
                            value_type=float,
                        ),
                    }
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
]               ,
                condition=IfCondition(debug),
            ),
        ]
    )
