#!/usr/bin/env python3
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    home_dir = os.path.expanduser('~')
    pluglog_dir = os.path.join(home_dir, '.ros', 'pluglog', 'rgi_gripper_rot_driver')
    core_dump_log = os.path.join(pluglog_dir, 'rgi_gripper_rot_driver_core_dump.log')

    env = [
        SetEnvironmentVariable(name='ROS_SPDLOG_DIR', value=pluglog_dir),
        SetEnvironmentVariable(name='BT_COREDUMP_LOGFILE', value=core_dump_log),
        SetEnvironmentVariable(name='ROS_SPDLOG_FILE_LEVEL', value='info'),
        SetEnvironmentVariable(name='ROS_SPDLOG_CONSOLE_LEVEL', value='info'),
        SetEnvironmentVariable(
            name='RCUTILS_CONSOLE_OUTPUT_FORMAT',
            value=(
                '{date_time_with_ms} [{function_name}:{line_number}] '
                '\t[{severity}] [{name}]: {message}'
            ),
        ),
        SetEnvironmentVariable(name='RCUTILS_COLORIZED_OUTPUT', value='1'),
    ]

    args = [
        DeclareLaunchArgument('port',               default_value='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG004OJA-if00-port0'),
        DeclareLaunchArgument('baudrate',           default_value='115200'),
        DeclareLaunchArgument('device_id',          default_value='1'),
        DeclareLaunchArgument('timeout',            default_value='1.0'),
        DeclareLaunchArgument('reconnect_period_s', default_value='1.0'),
        DeclareLaunchArgument('state_pub_hz',       default_value='30.0'),
        DeclareLaunchArgument('cmd_topic',          default_value='/end_tool_dahuan_cmd'),
        DeclareLaunchArgument('state_topic',        default_value='/end_tool_dahuan_state'),
        DeclareLaunchArgument('force',              default_value='100'),
        DeclareLaunchArgument('speed',              default_value='100'),
        DeclareLaunchArgument('rot_force',          default_value='100'),
        DeclareLaunchArgument('rot_speed',          default_value='60'),
    ]

    node = Node(
        package='rgi_gripper_cpp',
        executable='driver_rot_node',
        name='rgi_gripper_rot_driver',
        output='screen',
        parameters=[{
            'port':               LaunchConfiguration('port'),
            'baudrate':           LaunchConfiguration('baudrate'),
            'device_id':          LaunchConfiguration('device_id'),
            'timeout':            LaunchConfiguration('timeout'),
            'reconnect_period_s': LaunchConfiguration('reconnect_period_s'),
            'state_pub_hz':       LaunchConfiguration('state_pub_hz'),
            'cmd_topic':          LaunchConfiguration('cmd_topic'),
            'state_topic':        LaunchConfiguration('state_topic'),
            'force':              LaunchConfiguration('force'),
            'speed':              LaunchConfiguration('speed'),
            'rot_force':          LaunchConfiguration('rot_force'),
            'rot_speed':          LaunchConfiguration('rot_speed'),
        }],
    )

    return LaunchDescription(env + args + [node])
