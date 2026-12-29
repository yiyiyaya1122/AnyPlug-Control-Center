from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    share = Path(get_package_share_directory("anyplug_tasks"))
    dpi_sim = LaunchConfiguration("dpi_sim").perform(context) == "true"
    params = share / "config" / ("task_server_sim.yaml" if dpi_sim else "task_server.yaml")
    actions = [
        Node(
            package="anyplug_tasks",
            executable="task_server",
            name="task_server",
            output="screen",
            parameters=[str(params)],
        )
    ]
    if dpi_sim:
        actions.append(
            Node(
                package="anyplug_control",
                executable="dpi_control_node",
                name="dpi_controller",
                arguments=["--simulation"],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("dpi_sim", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=start),
    ])
