from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "end_tool_topicname",
            default_value="/rgi_gripper_rot_driver/end_tool_dahuan_cmd",
        ),
        DeclareLaunchArgument(
            "end_tool_state_topicname",
            default_value="/rgi_gripper_rot_driver/end_tool_dahuan_state",
        ),
        Node(
            package="end_tool_control",
            executable="end_tool_control_node",
            name="tool_control_service",
            output="both",
            parameters=[{
                "end_tool_topicname": LaunchConfiguration("end_tool_topicname"),
                "end_tool_state_topicname": LaunchConfiguration("end_tool_state_topicname"),
            }],
        ),
    ])
