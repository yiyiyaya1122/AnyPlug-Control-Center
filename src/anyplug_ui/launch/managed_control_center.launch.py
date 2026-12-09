from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    params = {"state_dir": LaunchConfiguration("state_dir").perform(context)}
    arguments = ["--backend", "managed"]
    if LaunchConfiguration("controls").perform(context).lower() == "true":
        arguments.append("--enable-legacy-controls")
    return [
        Node(package="anyplug_device_manager", executable="device_manager", name="anyplug_device_manager",
             parameters=[params], output="screen"),
        Node(package="anyplug_ui", executable="control_center", arguments=arguments,
             output="screen", ros_arguments=[]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("state_dir", default_value=str(Path.home()/".config/anyplug-control")),
        DeclareLaunchArgument("controls", default_value="true"),
        OpaqueFunction(function=start),
    ])
