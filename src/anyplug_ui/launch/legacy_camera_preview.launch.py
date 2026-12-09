"""Camera-only preview. Uses the previously installed AnyPlug drivers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def camera_actions(context):
    profile = Path(LaunchConfiguration("profile").perform(context))
    config = yaml.safe_load(profile.read_text(encoding="utf-8"))
    realsense = Path(get_package_share_directory("realsense2_camera")) / "launch/rs_launch.py"
    actions = []
    for name, serial in config["d405"].items():
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(realsense)),
            launch_arguments={
                "camera_name": name,
                "camera_namespace": "",
                "serial_no": f"_{serial}",
                "enable_color": "true",
                "enable_depth": "true",
                "depth_module.depth_profile": "640x480x15",
                "depth_module.color_profile": "640x480x15",
                "rgb_camera.color_profile": "640x480x15",
                "enable_sync": "false",
                "initial_reset": "false",
                "wait_for_device_timeout": "10.",
            }.items(),
        ))
    if LaunchConfiguration("berxel").perform(context).lower() == "true":
        berxel = Path(get_package_share_directory("berxel_camera_ros2")) / "launch/berxel_camera_iHawk100.launch.py"
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(berxel))))
    return actions


def generate_launch_description():
    profile = Path(get_package_share_directory("anyplug_ui")) / "config/all_in_one_preview.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value=str(profile)),
        DeclareLaunchArgument("berxel", default_value="true"),
        OpaqueFunction(function=camera_actions),
    ])
