#!/usr/bin/env python3
import os

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    port = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG004OJA-if00-port0"

    pluglog_dir = os.path.join(
        os.path.expanduser('~'), '.ros', 'pluglog', 'rgi_gripper_driver'
    )
    core_dump_log = os.path.join(pluglog_dir, 'rgi_gripper_driver_core_dump.log')
    env = [
        SetEnvironmentVariable('ROS_SPDLOG_DIR', pluglog_dir),
        SetEnvironmentVariable('BT_COREDUMP_LOGFILE', core_dump_log),
        SetEnvironmentVariable('ROS_SPDLOG_FILE_LEVEL', 'info'),
        SetEnvironmentVariable('ROS_SPDLOG_CONSOLE_LEVEL', 'info'),
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1'),
    ]

    return LaunchDescription(env + [
        Node(
            package='rgi_gripper_cpp',
            executable='driver_node',
            name='rgi_gripper_driver',
            output='screen',
            parameters=[{
                'port': port,
                'baudrate': 115200,
                'device_id': 1,
                'timeout': 1.8,
                'reconnect_period_s': 1.0,
                'state_pub_hz': 30.0,
                'cmd_topic': '/end_tool_dahuan_cmd',
                'state_topic': '/end_tool_dahuan_state',
                'force': 50,
                'speed': 60,
            }],
        ),
    ])
