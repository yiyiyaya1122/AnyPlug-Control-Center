"""Translate legacy machine YAML to validated device profiles."""
from pathlib import Path
import os
import re
import yaml

from .registry import slot, validate

SITE_MACHINE_YAML = Path.home() / ".ros" / "plugconfig" / "anyplug.machine.yaml"


def machine_yaml_path(configured=""):
    """Return the machine YAML path: explicit override, else the site file."""
    text = str(configured or os.environ.get("ANYPLUG_MACHINE_YAML", "")).strip()
    return Path(text).expanduser() if text else SITE_MACHINE_YAML

CAMERA_OPTIONS = {
    "depth_module.depth_profile", "depth_module.color_profile", "rgb_camera.color_profile",
    "depth_module.enable_auto_exposure", "rgb_camera.enable_auto_exposure",
    "depth_module.exposure", "rgb_camera.exposure", "align_depth.enable", "enable_sync",
    "initial_reset", "wait_for_device_timeout",
}


def flag(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str) and value.lower() in ("true", "false"):
        return value.lower() == "true"
    raise ValueError(f"Expected a boolean, got {value!r}")


def load_machine_profile(path):
    source = Path(path).expanduser()
    if not source.is_file():
        raise ValueError(f"Machine YAML not found: {source}")
    text = source.read_text(encoding="utf-8")
    if len(text.encode()) > 60_000:
        raise ValueError("Machine YAML exceeds 60 kB")
    return parse_machine_profile(text)


def parse_machine_profile(text):
    try:
        machine = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ValueError(f"Machine YAML is invalid: {error}") from error
    if not isinstance(machine, dict):
        raise ValueError("Machine profile must contain a YAML mapping")
    profiles = {}

    def add(role, model, config):
        if role in profiles:
            raise ValueError(f"Duplicate device: {role}")
        profiles[role] = validate(role, model, config)

    flexiv = machine.get("flexiv")
    dobot = machine.get("dobot")
    aubo = machine.get("aubo")
    if aubo is not None:
        if flexiv is not None or dobot is not None:
            raise ValueError("AUBO cannot share the arm slot with another model")
        if not isinstance(aubo, dict) or set(aubo) != {"ip"}:
            raise ValueError("AUBO read-only profile requires only ip")
        add("arm_main", "aubo_is7", {"address": aubo["ip"]})
    if flexiv is not None and dobot is not None:
        raise ValueError("Configure either flexiv or dobot, not both")
    if flexiv is not None:
        if not isinstance(flexiv, dict):
            raise ValueError("flexiv must be a mapping")
        config = {"serial": flexiv.get("robot_sn"), "auto_enable": flag(flexiv.get("auto_enable", False))}
        if "feedback_rate" in flexiv:
            config["feedback_rate"] = flexiv["feedback_rate"]
        add("arm_main", "flexiv_rizon4", config)
    if dobot is not None:
        if not isinstance(dobot, dict):
            raise ValueError("dobot must be a mapping")
        address = dobot.get("ip", dobot.get("address", dobot.get("ip_address")))
        config = {"address": address, "auto_enable": flag(dobot.get("auto_enable", False))}
        if "robot_type" in dobot:
            config["robot_type"] = dobot["robot_type"]
        add("arm_main", "dobot_pulsa7", config)
    tool = machine.get("rgi_gripper")
    if tool is not None:
        if not isinstance(tool, dict):
            raise ValueError("rgi_gripper must be a mapping")
        add("tool_main", "dahuan_rgi", {"port": tool.get("port"), **{
            key: tool[key] for key in ("device_id", "baudrate") if key in tool
        }})

    cameras = machine.get("cameras", [])
    if not isinstance(cameras, list) or len(cameras) > 24:
        raise ValueError("cameras must be a list of up to 24 devices")
    skipped = []
    for camera in cameras:
        if not isinstance(camera, dict):
            raise ValueError("Each camera must be a mapping")
        name = camera.get("camera_name")
        if not isinstance(name, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]{0,31}", name):
            raise ValueError("Each camera needs a ROS-safe camera_name")
        if not flag(camera.get("enable", True)):
            skipped.append(name)
            continue
        if slot(name)[0] != "camera":
            raise ValueError(f"{name} is reserved for a non-camera device")
        model = camera.get("model", "berxel_100e" if name == "camera_berxel" else "realsense_d405")
        config = {"serial": camera.get("serial_no", camera.get("serial_number"))}
        if model == "realsense_d405":
            config.update(depth=flag(camera.get("enable_depth", True)), driver_options={
                key: (str(value).lower() if isinstance(value, bool) else str(value))
                for key, value in camera.items() if key in CAMERA_OPTIONS
            })
            if not flag(camera.get("enable_color", True)):
                raise ValueError(f"{name} disables RGB; the managed camera currently uses RGB for readiness")
        add(name, model, config)
    if not profiles:
        raise ValueError("No compatible enabled devices in the machine profile")
    return profiles, machine.get("ros_domain_id"), skipped
