"""Default entry point: the complete reference algorithm only."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bullet_speed",
                default_value="13.5",
                description="Initial projectile speed in m/s",
            ),
            DeclareLaunchArgument(
                "debug",
                default_value="false",
                description="Show only the prediction-data window",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("reference_auto_aim"),
                            "launch",
                            "reference_auto_aim.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "bullet_speed": LaunchConfiguration("bullet_speed"),
                    "debug": LaunchConfiguration("debug"),
                }.items(),
            )
        ]
    )
