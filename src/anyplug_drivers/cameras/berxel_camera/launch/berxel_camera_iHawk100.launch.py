"""Launch berxel_camera_ros2 node and rviz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    paramer_dir = os.path.join(get_package_share_directory('berxel_camera_ros2'), 'config', 'berxel_ihawk_100E.yaml')
    rviz_config_dir = os.path.join(get_package_share_directory('berxel_camera_ros2'), 'rviz', 'berxel_default.rviz')
    pluglog_dir = os.path.join(
        os.path.expanduser('~'), '.ros', 'pluglog', 'berxel_camera_ros2'
    )
    return LaunchDescription([
        SetEnvironmentVariable(name='ROS_SPDLOG_DIR', value=pluglog_dir),
        SetEnvironmentVariable(name='ROS_SPDLOG_FILE_LEVEL', value='info'),
        SetEnvironmentVariable(name='ROS_SPDLOG_CONSOLE_LEVEL', value='info'),
        Node(
            package='berxel_camera_ros2',
            namespace='camera_berxel',
            executable='berxel_camera_ros2',
            name='berxel',
            parameters=[paramer_dir],
            output='screen'),

        # Rviz
        # Node(
        #     package='rviz2', node_executable='rviz2', output='screen',
        #     arguments=['--display-config', rviz_config_dir]),
    ])