from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device_index", default_value="0"),
        DeclareLaunchArgument("timeout_ms", default_value="2000"),
        DeclareLaunchArgument("use_software_trigger", default_value="true"),
        DeclareLaunchArgument("service_name", default_value="/idmvs/read_code"),
        Node(
            package="idmvs_camera",
            executable="idmvs_reader_node",
            name="idmvs_reader_node",
            output="screen",
            parameters=[{
                "device_index": ParameterValue(LaunchConfiguration("device_index"), value_type=int),
                "timeout_ms": ParameterValue(LaunchConfiguration("timeout_ms"), value_type=int),
                "use_software_trigger": ParameterValue(
                    LaunchConfiguration("use_software_trigger"), value_type=bool),
                "service_name": LaunchConfiguration("service_name"),
            }],
        ),
    ])
