import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

try:
    _GOAL_POSES_YAML_DEFAULT = os.path.join(
        get_package_share_directory('task_handle'),
        'config',
        'compute_flange_goals.yaml',
    )
except Exception:
    _GOAL_POSES_YAML_DEFAULT = ''


def generate_launch_description():
    home_dir = os.path.expanduser('~')

    pluglog_dir = os.path.join(home_dir, '.ros', 'pluglog', 'task_handle')

    env = [
        SetEnvironmentVariable(name='ROS_SPDLOG_DIR', value=pluglog_dir),
        SetEnvironmentVariable(name='ROS_SPDLOG_FILE_LEVEL', value='info'),
        SetEnvironmentVariable(name='ROS_SPDLOG_CONSOLE_LEVEL', value='info'),
        SetEnvironmentVariable(
            name='RCUTILS_CONSOLE_OUTPUT_FORMAT',
            value=(
                '{time} [{function_name}:{line_number}] '
                '\t[{severity}] [{name}]: {message}'
            ),
        ),
        SetEnvironmentVariable(name='RCUTILS_COLORIZED_OUTPUT', value='1'),
    ]

    args = [
        DeclareLaunchArgument('publish_rate',               default_value='15'),
        DeclareLaunchArgument('pedal_key',                  default_value='scroll_lock'),
        DeclareLaunchArgument('start_key',                  default_value='f1'),
        DeclareLaunchArgument('stop_key',                   default_value='f2'),
        DeclareLaunchArgument('left_rotation_key',          default_value='f4'),
        DeclareLaunchArgument('right_rotation_key',         default_value='f5'),
        DeclareLaunchArgument('line_tool_key',              default_value='f6'),
        DeclareLaunchArgument('tool_2init_key',             default_value='f7'),
        DeclareLaunchArgument('arm_pos1_key',               default_value='f8'),
        DeclareLaunchArgument('arm_pos2_key',               default_value='no work'),
        DeclareLaunchArgument('arm_plug2work_key',          default_value='f10'),
        DeclareLaunchArgument('end_tool_topicname',         default_value='/rgi_gripper_rot_driver/end_tool_dahuan_cmd'),
        DeclareLaunchArgument('end_tool_state_topicname',   default_value='/rgi_gripper_rot_driver/end_tool_dahuan_state'),
        DeclareLaunchArgument('arm_free_enable_servername', default_value='/enable_free_drive'),
        DeclareLaunchArgument('arm_pose_enable_servername', default_value='/enable_cart_tracking'),
        DeclareLaunchArgument('arm_pose_cmd_topicname',     default_value='/model/target_pose_arm'),
        DeclareLaunchArgument('arm_move_l_servername',      default_value='/arm/move_l'),
        DeclareLaunchArgument('arm_stop_servername',        default_value='/stop_robot'),
        DeclareLaunchArgument('input_pose_topic',           default_value='/robot/feedback_arm_tcp'),
        DeclareLaunchArgument('observed_service_ids',       default_value='2,3,4,5'),
    ]

    # C++ 可执行文件 task_handle_node，取代原 Python task_handle.task_handle_node:main
    node = Node(
        package='task_handle',
        executable='task_handle_node',
        name='task_handle_node',
        output='both',
        parameters=[{
            'publish_rate':               LaunchConfiguration('publish_rate'),
            'pedal_key':                  LaunchConfiguration('pedal_key'),
            'start_key':                  LaunchConfiguration('start_key'),
            'stop_key':                   LaunchConfiguration('stop_key'),
            'left_rotation_key':          LaunchConfiguration('left_rotation_key'),
            'right_rotation_key':         LaunchConfiguration('right_rotation_key'),
            'line_tool_key':              LaunchConfiguration('line_tool_key'),
            'tool_2init_key':             LaunchConfiguration('tool_2init_key'),
            'arm_pos1_key':               LaunchConfiguration('arm_pos1_key'),
            'arm_pos2_key':               LaunchConfiguration('arm_pos2_key'),
            'arm_plug2work_key':          LaunchConfiguration('arm_plug2work_key'),
            'end_tool_topicname':         LaunchConfiguration('end_tool_topicname'),
            'end_tool_state_topicname':   LaunchConfiguration('end_tool_state_topicname'),
            'arm_free_enable_servername': LaunchConfiguration('arm_free_enable_servername'),
            'arm_pose_enable_servername': LaunchConfiguration('arm_pose_enable_servername'),
            'arm_pose_cmd_topicname':     LaunchConfiguration('arm_pose_cmd_topicname'),
            'arm_move_l_servername':      LaunchConfiguration('arm_move_l_servername'),
            'arm_stop_servername':        LaunchConfiguration('arm_stop_servername'),
            'input_pose_topic':           LaunchConfiguration('input_pose_topic'),
            'observed_service_ids':       LaunchConfiguration('observed_service_ids'),
            'arm_free_key': 'home',
            'arm_pose_key': 'f12',
            'arm_joint_key': 'end',
        }]
    )

    return LaunchDescription(env + args + [node])
