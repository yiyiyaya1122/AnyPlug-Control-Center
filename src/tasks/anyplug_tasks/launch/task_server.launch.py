from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("anyplug_tasks"))
    return LaunchDescription([
        Node(
            package="anyplug_tasks",
            executable="task_server",
            name="task_server",
            output="screen",
            parameters=[str(share / "config" / "task_server.yaml")],
        )
    ])
