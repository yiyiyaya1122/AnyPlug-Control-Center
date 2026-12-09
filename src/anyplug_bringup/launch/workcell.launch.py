from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_profile = PathJoinSubstitution(
        [FindPackageShare("anyplug_bringup"), "config", "workcells", "mock_flexiv.yaml"]
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "profile",
            default_value=default_profile,
            description="Absolute path to a Mock workcell YAML profile.",
        ),
        Node(
            package="anyplug_core",
            executable="workcell_status",
            parameters=[{"profile": LaunchConfiguration("profile")}],
            output="screen",
        ),
    ])
