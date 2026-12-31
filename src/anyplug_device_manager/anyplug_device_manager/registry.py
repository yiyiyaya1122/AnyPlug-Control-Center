"""Approved driver packages and their launch arguments."""
import os
import re
from math import isfinite
from pathlib import Path

SLOTS = {
    "arm_main": ("arm", "Primary robot"),
    "tool_main": ("tool", "End Effector"),
    "cam_0": ("camera", "Camera 0"),
    "cam_1": ("camera", "Camera 1"),
    "cam_3": ("camera", "Camera 3"),
    "cam_4": ("camera", "Camera 4"),
    "camera_berxel": ("camera", "Berxel camera"),
}

def slot(role):
    if role in SLOTS:
        return SLOTS[role]
    if isinstance(role, str) and re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]{0,31}", role):
        return "camera", role
    raise ValueError("Unknown device slot")


MODELS = {
    "aubo_is7": {
        "kind": "arm", "label": "AUBO-iS7 (ROS2)", "fields": {
            "address": {"label": "Controller IP", "type": "string", "required": True, "default": "192.168.10.101"},
        },
    },
    "flexiv_rizon4": {
        "kind": "arm", "label": "Flexiv Rizon 4", "fields": {
            "serial": {"label": "Robot serial", "type": "string", "required": True, "default": ""},
            "auto_enable": {"label": "Enable robot on driver startup", "type": "bool", "default": False},
        },
    },
    "dobot_pulsa7": {
        "kind": "arm", "label": "DOBOT PULSA 7", "fields": {
            "address": {"label": "Controller IP", "type": "string", "required": True, "default": "192.168.5.1"},
            "auto_enable": {"label": "Enable robot on driver startup", "type": "bool", "default": False},
        },
    },
    "dahuan_rgi": {
        "kind": "tool", "label": "DH Robotics RGI", "fields": {
            "port": {"label": "Serial device path", "type": "string", "required": True, "default": ""},
            "device_id": {"label": "Modbus address", "type": "integer", "minimum": 1, "maximum": 247, "default": 1},
            "baudrate": {"label": "Baud rate", "type": "integer", "minimum": 9600, "maximum": 115200, "default": 115200},
        },
    },
    "realsense_d405": {
        "kind": "camera", "label": "Intel RealSense D405", "fields": {
            "serial": {"label": "SDK serial", "type": "string", "required": True, "default": ""},
            "depth": {"label": "Publish depth", "type": "bool", "default": True},
        },
    },
    "berxel_100e": {
        "kind": "camera", "label": "Berxel 100E", "fields": {
            "serial": {"label": "SDK serial", "type": "string", "required": True, "default": ""},
        },
    },
}


def validate(device_id, model, config):
    if model not in MODELS or slot(device_id)[0] != MODELS[model]["kind"]:
        raise ValueError("Model is incompatible with this device slot")
    schema = MODELS[model]["fields"]
    extras = ({"driver_options"} if model == "realsense_d405" else
              {"feedback_rate"} if model == "flexiv_rizon4" else
              {"robot_type"} if model == "dobot_pulsa7" else set())
    if not isinstance(config, dict) or set(config) - set(schema) - extras:
        raise ValueError("Unexpected configuration field")
    clean = {}
    if model == "flexiv_rizon4" and "feedback_rate" in config:
        rate = float(config["feedback_rate"])
        if not isfinite(rate) or not 1 <= rate <= 1000:
            raise ValueError("Flexiv feedback rate must be 1–1000 Hz")
        clean["feedback_rate"] = rate
    if model == "realsense_d405" and "driver_options" in config:
        from .machine_profile import CAMERA_OPTIONS

        options = config["driver_options"]
        if not isinstance(options, dict) or any(
            key not in CAMERA_OPTIONS or not isinstance(value, str) or not re.fullmatch(r"[0-9A-Za-z.,+\-]+", value)
            for key, value in options.items()
        ):
            raise ValueError("Unsupported RealSense launch option")
        clean["driver_options"] = options
    if model == "dobot_pulsa7":
        robot_type = str(config.get("robot_type", "cr5")).strip()
        if not re.fullmatch(r"[-_.A-Za-z0-9]+", robot_type):
            raise ValueError("DOBOT robot_type contains unsupported characters")
        clean["robot_type"] = robot_type
    for key, rule in schema.items():
        value = config.get(key, rule["default"])
        if rule["type"] == "string":
            if not isinstance(value, str) or not value.strip() or len(value) > 160:
                raise ValueError(f"{rule['label']} is required")
            value = value.strip()
            if key == "port":
                if not re.fullmatch(r"/dev/(?:serial/by-id/[-_.:+A-Za-z0-9]+|tty(?:USB|ACM)\d+)", value):
                    raise ValueError("Use /dev/serial/by-id/... or /dev/ttyUSB/ttyACM")
                # Resolve aliases so two different names cannot reserve the same port.
            elif key == "address":
                octets = value.split(".")
                if (len(octets) != 4 or any(
                        not octet.isdigit() or len(octet) > 3 or not 0 <= int(octet) <= 255 for octet in octets)):
                    raise ValueError("Controller IP must be an IPv4 address")
            elif not re.fullmatch(r"[-_.A-Za-z0-9]+", value):
                raise ValueError(f"{rule['label']} contains unsupported characters")
            elif model == "realsense_d405":
                value = value.lstrip("_")
                if not value.isdigit():
                    raise ValueError("D405 requires its numeric RealSense SDK serial")
        elif rule["type"] == "bool":
            if not isinstance(value, bool):
                raise ValueError(f"{rule['label']} must be a boolean")
        elif type(value) is not int or not rule["minimum"] <= value <= rule["maximum"]:
            raise ValueError(f"{rule['label']} is outside its supported range")
        clean[key] = value
    return {"model": model, "configuration": clean}


def identity(profile):
    model, config = profile["model"], profile["configuration"]
    if model == "dahuan_rgi":
        return "serial-port", str(Path(config["port"]).resolve())
    if model in ("aubo_is7", "dobot_pulsa7"):
        return "controller-ip", config["address"]
    return model, config["serial"].casefold()


def joint_hold(position, velocity, count, previous):
    """True when a joint sample is the right length and not moving."""
    positions = tuple(float(value) for value in position)
    valid = len(positions) == count and all(isfinite(value) for value in positions)
    if len(velocity) == count:
        still = valid and all(abs(float(value)) < .02 for value in velocity)
        return valid, still, positions if valid else previous
    if valid and previous is not None and len(previous) == count:
        still = all(abs(left - right) < .002 for left, right in zip(positions, previous))
    else:
        still = False
    return valid, still, positions if valid else previous


def command(role, profile):
    model, config = profile["model"], profile["configuration"]
    if model == "aubo_is7":
        return ("ros2", "launch", "aubo_driver", "aubo.launch.py",
                f"address:={config['address']}",
                f"controls:={str(os.environ.get('ANYPLUG_AUBO_MANUAL') == 'true').lower()}")
    if model == "dobot_pulsa7":
        return ("env", f"IP_address={config['address']}", f"DOBOT_TYPE={config.get('robot_type', 'cr5')}",
                "ros2", "launch", "dobot_bringup", "dobot_bringup_ros2.launch.py",
                f"auto_enable:={str(config.get('auto_enable', False)).lower()}")
    if model == "flexiv_rizon4":
        return ("ros2", "launch", "flexiv_ros2_driver", "flexiv_driver.launch.py",
                f"robot_sn:={config['serial']}", f"auto_enable:={str(config['auto_enable']).lower()}",
                f"feedback_rate:={config.get('feedback_rate', 40.0)}")
    if model == "dahuan_rgi":
        return ("ros2", "launch", "rgi_gripper", "rgi_rot.launch.py", f"port:={config['port']}",
                f"device_id:={config['device_id']}", f"baudrate:={config['baudrate']}")
    if model == "realsense_d405":
        options = {"initial_reset": "false", "depth_module.depth_profile": "640x480x15",
                   "depth_module.color_profile": "640x480x15", "rgb_camera.color_profile": "640x480x15",
                   "wait_for_device_timeout": "10.", **config.get("driver_options", {})}
        return ("ros2", "launch", "realsense2_camera", "rs_launch.py",
                "camera_namespace:=/", f"camera_name:={role}",
                f"serial_no:=_{config['serial']}", "enable_color:=true",
                f"enable_depth:={str(config['depth']).lower()}",
                *(f"{key}:={value}" for key, value in options.items()))
    from ament_index_python.packages import get_package_share_directory

    berxel = Path(get_package_share_directory("berxel_camera_ros2")) / "config/berxel_ihawk_100E.yaml"
    return ("ros2", "run", "berxel_camera_ros2", "berxel_camera_ros2", "--ros-args",
            "-r", f"__ns:=/{role}", "-r", "__node:=berxel", "--params-file", str(berxel),
            "-p", f"serial_number:={config['serial']}")
