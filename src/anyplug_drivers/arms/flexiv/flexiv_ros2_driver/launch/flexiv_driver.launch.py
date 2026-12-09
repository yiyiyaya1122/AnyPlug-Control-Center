import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_yaml_value(raw_value, name):
    try:
        return yaml.safe_load(raw_value)
    except yaml.YAMLError as exc:
        raise RuntimeError(f"参数{name}解析失败: {raw_value}") from exc


def _parse_whitelist(raw_value):
    if raw_value is None:
        return None
    raw_value = raw_value.strip()
    if not raw_value:
        return None
    parsed = _parse_yaml_value(raw_value, "network_interface_whitelist")
    if parsed is None:
        return None
    if isinstance(parsed, list):
        return parsed if parsed else None
    if isinstance(parsed, str):
        items = [item.strip() for item in parsed.split(",") if item.strip()]
        return items if items else None
    raise RuntimeError(
        "参数network_interface_whitelist必须是列表或逗号分隔字符串"
    )


def _launch_setup(context, *args, **kwargs):
    params = {
        "robot_sn": _parse_yaml_value(
            LaunchConfiguration("robot_sn").perform(context), "robot_sn"
        ),
        "auto_enable": _parse_yaml_value(
            LaunchConfiguration("auto_enable").perform(context), "auto_enable"
        ),
        "feedback_rate": _parse_yaml_value(
            LaunchConfiguration("feedback_rate").perform(context),
            "feedback_rate",
        ),
        "tracking_rate": _parse_yaml_value(
            LaunchConfiguration("tracking_rate").perform(context),
            "tracking_rate",
        ),
        "tracking_max_linear_vel": _parse_yaml_value(
            LaunchConfiguration("tracking_max_linear_vel").perform(context),
            "tracking_max_linear_vel",
        ),
        "tracking_max_angular_vel": _parse_yaml_value(
            LaunchConfiguration("tracking_max_angular_vel").perform(context),
            "tracking_max_angular_vel",
        ),
        "tracking_max_linear_acc": _parse_yaml_value(
            LaunchConfiguration("tracking_max_linear_acc").perform(context),
            "tracking_max_linear_acc",
        ),
        "tracking_max_angular_acc": _parse_yaml_value(
            LaunchConfiguration("tracking_max_angular_acc").perform(context),
            "tracking_max_angular_acc",
        ),
        "tracking_cpu_affinity": _parse_yaml_value(
            LaunchConfiguration("tracking_cpu_affinity").perform(context),
            "tracking_cpu_affinity",
        ),
        "tracking_max_joint_vel": _parse_yaml_value(
            LaunchConfiguration("tracking_max_joint_vel").perform(context),
            "tracking_max_joint_vel",
        ),
        "tracking_max_joint_acc": _parse_yaml_value(
            LaunchConfiguration("tracking_max_joint_acc").perform(context),
            "tracking_max_joint_acc",
        ),
        "enable_iostat": _parse_yaml_value(
            LaunchConfiguration("enable_iostat").perform(context),
            "enable_iostat",
        ),
        "workspace_guard_enabled": _parse_yaml_value(
            LaunchConfiguration("workspace_guard_enabled").perform(context),
            "workspace_guard_enabled",
        ),
        "workspace_guard_min_xyz": _parse_yaml_value(
            LaunchConfiguration("workspace_guard_min_xyz").perform(context),
            "workspace_guard_min_xyz",
        ),
        "workspace_guard_max_xyz": _parse_yaml_value(
            LaunchConfiguration("workspace_guard_max_xyz").perform(context),
            "workspace_guard_max_xyz",
        ),
        "workspace_guard_violation_consecutive": _parse_yaml_value(
            LaunchConfiguration("workspace_guard_violation_consecutive").perform(context),
            "workspace_guard_violation_consecutive",
        ),
    }

    whitelist = _parse_whitelist(
        LaunchConfiguration("network_interface_whitelist").perform(context)
    )
    if whitelist is not None:
        params["network_interface_whitelist"] = whitelist

    return [
        Node(
            package="flexiv_ros2_driver",
            executable="flexiv_driver",
            name="flexiv_driver",
            output="screen",
            parameters=[params],
        )
    ]


def generate_launch_description():
    home_dir = os.path.expanduser("~")
    pluglog_dir = os.path.join(home_dir, ".ros", "pluglog", "flexiv_driver")
    core_dump_log = os.path.join(pluglog_dir, "flexiv_driver.log")
    env = [
        SetEnvironmentVariable(name="ROS_SPDLOG_DIR", value=pluglog_dir),
        SetEnvironmentVariable(name="BT_COREDUMP_LOGFILE", value=core_dump_log),
    ]
    return LaunchDescription(
        env
        + [
            DeclareLaunchArgument(
                "robot_sn",
                default_value="Rizon4s-123456",
                description="机器人序列号",
            ),
            DeclareLaunchArgument(
                "network_interface_whitelist",
                default_value="",
                description="可用网卡IP列表(例如: \"['192.168.1.2']\" 或 \"192.168.1.2,192.168.1.3\")",
            ),
            DeclareLaunchArgument(
                "auto_enable",
                default_value="true",
                description="自动使能机器人",
            ),
            DeclareLaunchArgument(
                "feedback_rate",
                default_value="10.0",
                description="反馈发布频率Hz",
            ),
            DeclareLaunchArgument(
                "tracking_rate",
                default_value="1000.0",
                description="跟踪周期Hz",
            ),
            DeclareLaunchArgument(
                "tracking_max_linear_vel",
                default_value="0.2",
                description="跟踪最大线速度(m/s)",
            ),
            DeclareLaunchArgument(
                "tracking_max_angular_vel",
                default_value="1.0",
                description="跟踪最大角速度(rad/s)",
            ),
            DeclareLaunchArgument(
                "tracking_max_linear_acc",
                default_value="1.0",
                description="跟踪最大线加速度(m/s^2)",
            ),
            DeclareLaunchArgument(
                "tracking_max_angular_acc",
                default_value="5.0",
                description="跟踪最大角加速度(rad/s^2)",
            ),
            DeclareLaunchArgument(
                "tracking_cpu_affinity",
                default_value="3",
                description="追踪线程CPU绑核(-1不绑核，0~num_cores-1)",
            ),
            DeclareLaunchArgument(
                "tracking_max_joint_vel",
                default_value="1.0",
                description="关节跟踪最大角速度(rad/s)",
            ),
            DeclareLaunchArgument(
                "tracking_max_joint_acc",
                default_value="1.5",
                description="关节跟踪最大角加速度(rad/s^2)",
            ),
            DeclareLaunchArgument(
                "enable_iostat",
                default_value="true",
                description="是否启用IO监控功能",
            ),
            DeclareLaunchArgument(
                "workspace_guard_enabled",
                default_value="true",
                description="是否启用TCP工作空间约束（越界后自动停止）",
            ),
            DeclareLaunchArgument(
                "workspace_guard_min_xyz",
                default_value="[-0.25, -1.0, -0.1]",
                description="工作空间XYZ下界 [x_min, y_min, z_min]，默认无界",
            ),
            DeclareLaunchArgument(
                "workspace_guard_max_xyz",
                default_value="[0.8, 0.3, 1.0]",
                description="工作空间XYZ上界 [x_max, y_max, z_max]，默认无界",
            ),
            DeclareLaunchArgument(
                "workspace_guard_violation_consecutive",
                default_value="2",
                description="连续越界多少次后触发停止（防单次误触发）",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )

