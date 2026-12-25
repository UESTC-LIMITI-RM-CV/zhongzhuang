from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    image_topic = LaunchConfiguration("image_topic")
    debug = LaunchConfiguration("debug")
    score_threshold = LaunchConfiguration("score_threshold")
    nms_threshold = LaunchConfiguration("nms_threshold")
    enable_refine = LaunchConfiguration("enable_refine")

    return LaunchDescription(
        [
            DeclareLaunchArgument("image_topic", default_value="/image_raw"),
            DeclareLaunchArgument("debug", default_value="true"),
            DeclareLaunchArgument("score_threshold", default_value="0.5"),
            DeclareLaunchArgument("nms_threshold", default_value="0.3"),
            DeclareLaunchArgument("enable_refine", default_value="true"),
            Node(
                package="armor_detector",
                executable="armor_detector_node",
                name="armor_detector",
                output="screen",
                parameters=[
                    {
                        "image_topic": image_topic,
                        "debug": ParameterValue(debug, value_type=bool),
                        "score_threshold": ParameterValue(score_threshold, value_type=float),
                        "nms_threshold": ParameterValue(nms_threshold, value_type=float),
                        "enable_refine": ParameterValue(enable_refine, value_type=bool),
                    }
                ],
            ),
        ]
    )
