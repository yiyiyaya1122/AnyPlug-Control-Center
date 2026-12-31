from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("address", default_value="192.168.10.101"),
        DeclareLaunchArgument("controls", default_value="false"),
        DeclareLaunchArgument("feedback_rate", default_value="4.0"),
        Node(package="aubo_driver", executable="driver", name="aubo_driver", output="screen",
             parameters=[{"address": LaunchConfiguration("address"),
                          "controls": ParameterValue(LaunchConfiguration("controls"), value_type=bool),
                          "feedback_rate": ParameterValue(LaunchConfiguration("feedback_rate"), value_type=float)}]),
    ])
