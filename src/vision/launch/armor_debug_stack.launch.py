from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # armor_detector 在 camera 模式下直接通过 MVS SDK 取图，不发布 /image_raw。
    # 因此调试窗口默认订阅 detector 自己发布的 /detector/result_img。
    detector_image_topic = LaunchConfiguration("image_topic")
    debug_image_topic = LaunchConfiguration("debug_image_topic")
    debug_compressed_image_topic = LaunchConfiguration("debug_compressed_image_topic")
    use_compressed_image = LaunchConfiguration("use_compressed_image")
    image_source = LaunchConfiguration("image_source")
    score_threshold = LaunchConfiguration("score_threshold")
    nms_threshold = LaunchConfiguration("nms_threshold")
    enable_refine = LaunchConfiguration("enable_refine")
    debug = LaunchConfiguration("debug")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_source",
                default_value="camera",
                description="camera = detector uses MVS SDK directly; topic = subscribe image_topic",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/image_raw",
                description="Input image topic used only when image_source:=topic",
            ),
            DeclareLaunchArgument(
                "debug_image_topic",
                default_value="/detector/result_img",
                description="Annotated image topic displayed by armor_debug_view",
            ),
            DeclareLaunchArgument(
                "debug_compressed_image_topic",
                default_value="/detector/result_img/compressed",
                description="Annotated JPEG topic displayed by armor_debug_view",
            ),
            DeclareLaunchArgument(
                "use_compressed_image",
                default_value="true",
                description="Use the compressed debug image stream",
            ),
            DeclareLaunchArgument("score_threshold", default_value="0.5"),
            DeclareLaunchArgument("nms_threshold", default_value="0.3"),
            DeclareLaunchArgument("enable_refine", default_value="true"),
            DeclareLaunchArgument(
                "debug",
                default_value="true",
                description="Publish /detector/result_img",
            ),
            Node(
                package="armor_detector",
                executable="armor_detector_node",
                name="armor_detector",
                output="screen",
                parameters=[
                    {
                        "image_source": image_source,
                        "image_topic": detector_image_topic,
                        "score_threshold": ParameterValue(score_threshold, value_type=float),
                        "nms_threshold": ParameterValue(nms_threshold, value_type=float),
                        "enable_refine": ParameterValue(enable_refine, value_type=bool),
                        "debug": ParameterValue(debug, value_type=bool),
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
                        "image_topic": debug_image_topic,
                        "compressed_image_topic": debug_compressed_image_topic,
                        "use_compressed_image": ParameterValue(
                            use_compressed_image, value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
