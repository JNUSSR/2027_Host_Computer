from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("params_file")
    package = LaunchConfiguration("algorithm_package")
    return LaunchDescription([
        DeclareLaunchArgument("algorithm_package", default_value="fast_livo2"),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare(package),
                "config", "mid360_recorded.yaml",
            ]),
        ),
        DeclareLaunchArgument("manual_trusted_pcd", default_value=""),
        DeclareLaunchArgument("manual_radius", default_value="0.1"),
        DeclareLaunchArgument("manual_unknown_weight", default_value="0.3"),
        DeclareLaunchArgument("manual_trusted_weight", default_value="1.0"),
        Node(
            package="mid360_live", executable="livox_cloud_converter",
            name="mid360_livo2_converter",
        ),
        Node(
            package=package, executable="fastlivo_mapping",
            name="laserMapping", parameters=[config, {
                "manual_weight.trusted_pcd": ParameterValue(LaunchConfiguration("manual_trusted_pcd"), value_type=str),
                "manual_weight.radius": ParameterValue(LaunchConfiguration("manual_radius"), value_type=float),
                "manual_weight.unknown": ParameterValue(LaunchConfiguration("manual_unknown_weight"), value_type=float),
                "manual_weight.trusted": ParameterValue(LaunchConfiguration("manual_trusted_weight"), value_type=float),
            }],
            additional_env={"LIVO_SENSOR_ODOM_TIME": "1"},
            output="screen",
        ),
    ])
