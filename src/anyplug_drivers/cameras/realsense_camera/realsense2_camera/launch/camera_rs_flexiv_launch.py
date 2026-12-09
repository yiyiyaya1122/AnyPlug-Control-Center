"""
通过 YAML 配置 RealSense 列表（任意台数、每台独立参数）。

**必须**通过 launch 参数 machine_yaml 传入 anyplug.machine.yaml 的绝对路径
（例如 exec_tmux: machine_yaml:=${ANYPLUG_MACHINE_YAML}）。

YAML：cameras 为列表；每台须含 camera_name、serial_no。
若无有效 cameras，不启动任何 RealSense 节点。
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

try:
    import yaml
except ImportError as exc:
    raise ImportError(
        'camera_rs_flexiv_launch requires PyYAML (e.g. apt install python3-yaml)'
    ) from exc


def _resolve_machine_yaml_path(arg: str) -> tuple[str | None, str]:
    """仅接受显式路径；不自动搜索文件。"""
    s = (arg or '').strip()
    if not s:
        return None, (
            '未提供 machine_yaml。必须传参，例如: '
            'ros2 launch realsense2_camera camera_rs_flexiv_launch.py '
            'machine_yaml:=/path/to/anyplug.machine.yaml'
        )
    p = os.path.realpath(os.path.expanduser(s))
    if not os.path.isfile(p):
        return None, f'machine_yaml 不是有效文件: {s}'
    return p, p


def _load_yaml_dict(path: str) -> dict:
    if not path or not os.path.isfile(path):
        return {}
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data if isinstance(data, dict) else {}


def _str_dict(d):
    out = {}
    for k, v in d.items():
        if k is None or v is None:
            continue
        out[str(k)] = v if isinstance(v, str) else str(v)
    return out


def _cameras_from_config(data):
    if not data or not isinstance(data, dict):
        return []
    cams = data.get('cameras')
    if cams is None:
        return []
    if not isinstance(cams, list):
        return []
    result = []
    for row in cams:
        if not isinstance(row, dict):
            continue
        name = row.get('camera_name')
        serial = row.get('serial_no')
        if not name or serial is None or str(serial).strip() == '':
            continue
        # 使能为 false 时跳过，不启动该相机节点
        enable = str(row.get('enable', 'true')).strip().lower()
        if enable == 'false':
            continue
        args = _str_dict(dict(row))
        args['camera_name'] = str(name)
        args['serial_no'] = str(serial).strip()
        result.append(args)
    return result


def create_camera_launch(camera_config):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'),
                'launch',
                'rs_launch.py'
            ])
        ]),
        launch_arguments=camera_config.items(),
    )


def _launch_setup(context, *args, **kwargs):
    argval = LaunchConfiguration('machine_yaml').perform(context)
    path, hint = _resolve_machine_yaml_path(argval)
    if not path:
        return [
            LogInfo(msg='[camera_rs_flexiv_launch] ' + hint),
        ]
    cfg = _load_yaml_dict(path)
    configs = _cameras_from_config(cfg)
    if not configs:
        return [
            LogInfo(
                msg=(
                    f'[camera_rs_flexiv_launch] 已加载 {path}，其中无有效 cameras，未启动 RealSense。'
                ),
            ),
        ]
    return [create_camera_launch(c) for c in configs]


def generate_launch_description():
    pluglog_dir = os.path.join(
        os.path.expanduser('~'), '.ros', 'pluglog', 'realsense2_camera'
    )
    env = [
        SetEnvironmentVariable(name='ROS_SPDLOG_DIR', value=pluglog_dir),
        SetEnvironmentVariable(name='ROS_SPDLOG_FILE_LEVEL', value='info'),
        SetEnvironmentVariable(name='ROS_SPDLOG_CONSOLE_LEVEL', value='info'),
    ]
    return LaunchDescription(env + [
        DeclareLaunchArgument(
            'machine_yaml',
            default_value='',
            description=(
                '必填（运行时须传入非空路径）: anyplug.machine.yaml 绝对路径。'
                ' 例: machine_yaml:=${ANYPLUG_MACHINE_YAML}'
            ),
        ),
        OpaqueFunction(function=_launch_setup),
    ])
