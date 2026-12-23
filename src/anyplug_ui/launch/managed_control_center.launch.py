from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    params = {
        "state_dir": LaunchConfiguration("state_dir").perform(context),
        "machine_yaml": LaunchConfiguration("machine_yaml").perform(context),
        "auto_start": LaunchConfiguration("auto_start").perform(context).lower() == "true",
    }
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
    tasks = LaunchConfiguration("tasks").perform(context).lower()
    if tasks not in ("auto", "true", "false"):
        raise ValueError("tasks must be auto, true or false")
    if controls and tasks != "false":
        try:
            share = Path(get_package_share_directory("anyplug_tasks"))
        except PackageNotFoundError:
            if tasks == "true":
                raise
            nodes.append(LogInfo(msg="anyplug_tasks is unavailable, skipping the task server."))
        else:
            nodes.append(Node(package="anyplug_tasks", executable="task_server",
                              parameters=[str(share / "config" / "task_server.yaml")], output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("state_dir", default_value=str(Path.home()/".config/anyplug-control")),
        DeclareLaunchArgument("machine_yaml", default_value="",
                              description="Machine YAML loaded at startup. Empty keeps the saved device list."),
        DeclareLaunchArgument("auto_start", default_value="true",
                              description="Start drivers from machine_yaml after the manager launches."),
        DeclareLaunchArgument("controls", default_value="true"),
        DeclareLaunchArgument("tasks", default_value="auto", description="Start the task server"),
        OpaqueFunction(function=start),
    ])
