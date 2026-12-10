from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    params = {"state_dir": LaunchConfiguration("state_dir").perform(context)}
    arguments = ["--backend", "managed"]
    controls = LaunchConfiguration("controls").perform(context).lower() == "true"
    if controls:
        arguments.append("--enable-legacy-controls")
    nodes = [
        Node(package="anyplug_device_manager", executable="device_manager", name="anyplug_device_manager",
             parameters=[params], output="screen"),
        Node(package="anyplug_ui", executable="control_center", arguments=arguments,
             output="screen", ros_arguments=[]),
    ]
    if controls and LaunchConfiguration("waypoint_tasks").perform(context).lower() == "true":
        override = LaunchConfiguration("waypoint_config").perform(context)
        settings = (Path(override).expanduser().resolve() if override else
                    Path(get_package_share_directory("anyplug_tasks")) / "config/pulsa7_waypoints.yaml")
        nodes.append(Node(package="anyplug_tasks", executable="waypoint_executor",
                          parameters=[str(settings)], output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("state_dir", default_value=str(Path.home()/".config/anyplug-control")),
        DeclareLaunchArgument("controls", default_value="true"),
        DeclareLaunchArgument("waypoint_tasks", default_value="true"),
        DeclareLaunchArgument("waypoint_config", default_value="", description="Waypoint task YAML override"),
        OpaqueFunction(function=start),
    ])
