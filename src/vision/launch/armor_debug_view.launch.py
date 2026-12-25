from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    image_topic = LaunchConfiguration("image_topic")
    compressed_image_topic = LaunchConfiguration("compressed_image_topic")
    use_compressed_image = LaunchConfiguration("use_compressed_image")
    draw_armors = LaunchConfiguration("draw_armors")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_topic",
                default_value="/detector/result_img",
                description="Image topic displayed by armor_debug_view",
            ),
            DeclareLaunchArgument(
                "compressed_image_topic",
                default_value="/detector/result_img/compressed",
                description="JPEG image topic displayed by armor_debug_view",
            ),
            DeclareLaunchArgument(
                "use_compressed_image",
                default_value="true",
                description="Use the compressed debug image stream",
            ),
            DeclareLaunchArgument(
                "draw_armors",
                default_value="true",
                description="Draw detector/PnP armor outlines over the image",
            ),
            Node(
                package="vision",
                executable="armor_debug_view",
                name="armor_debug_view",
                output="screen",
                parameters=[
                    {
                        "image_topic": image_topic,
                        "compressed_image_topic": compressed_image_topic,
                        "use_compressed_image": ParameterValue(
                            use_compressed_image, value_type=bool
                        ),
                        "draw_armors": ParameterValue(draw_armors, value_type=bool),
                    }
                ],
            ),
        ]
    )
