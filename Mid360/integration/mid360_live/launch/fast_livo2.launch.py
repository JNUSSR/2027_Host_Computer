from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config = LaunchConfiguration("params_file")
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                get_package_share_directory("fast_livo2"),
                "config", "mid360_recorded.yaml",
            ]),
        ),
        Node(
            package="mid360_live", executable="livox_cloud_converter",
            name="mid360_livo2_converter",
        ),
        Node(
            package="fast_livo2", executable="fastlivo_mapping",
            name="laserMapping", parameters=[config],
            additional_env={"LIVO_SENSOR_ODOM_TIME": "1"},
            output="screen",
        ),
    ])
