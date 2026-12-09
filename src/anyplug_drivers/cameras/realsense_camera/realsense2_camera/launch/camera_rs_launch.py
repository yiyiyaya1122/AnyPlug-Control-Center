from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os
from launch.actions import SetEnvironmentVariable
import launch


def get_config_path():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    return os.path.realpath(os.path.join(current_dir, "..", "config"))


def create_camera_launch(camera_config):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'),
                'launch',
                'rs_launch.py'
            ])
        ]),
        launch_arguments=camera_config.items()
    )


def generate_launch_description():

    config_dir = get_config_path()

    # Configuration for 3x D405 cameras
    # exposure unit: microseconds (1us ~ 200000us); 10000 = 10ms
    # Both cams use the same manual exposure so demo data brightness is consistent.
    d405_configs = [
        {
            'camera_name': 'cam_1',
            'serial_no': '_230422271759',
            'depth_module.color_profile': '640x480x30',
            'rgb_camera.color_profile': '640x480x30',
            'enable_depth': 'false',
            'enable_color': 'true',
            # manual exposure: disable auto, fix at 10000 us
            'depth_module.enable_auto_exposure': 'false',
            'depth_module.exposure': '10000',
            'rgb_camera.enable_auto_exposure': 'false',
            'enable_sync': 'false',
            'initial_reset': 'false',
            'wait_for_device_timeout': '10.',
        },
        {
            'camera_name': 'cam_2',
            'serial_no': '_230322271874',
            'depth_module.color_profile': '640x480x30',
            'rgb_camera.color_profile': '640x480x30',
            'enable_depth': 'false',
            'enable_color': 'true',
            # manual exposure: disable auto, fix at 10000 us
            'depth_module.enable_auto_exposure': 'false',
            'depth_module.exposure': '10000',
            'rgb_camera.enable_auto_exposure': 'false',
            'enable_sync': 'false',
            'initial_reset': 'false',
            'wait_for_device_timeout': '10.',
        },
    ]

    # Create launch descriptions for all cameras
    launches = [create_camera_launch(config) for config in d405_configs]

    return LaunchDescription(launches)
