"""Translate legacy machine YAML to validated device profiles."""
import re
import yaml

from .registry import slot, validate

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

    arm = machine.get("flexiv")
    if arm is not None:
        if not isinstance(arm, dict):
            raise ValueError("flexiv must be a mapping")
        config = {"serial": arm.get("robot_sn"), "auto_enable": flag(arm.get("auto_enable", False))}
        if "feedback_rate" in arm:
            config["feedback_rate"] = arm["feedback_rate"]
        add("arm_main", "flexiv_rizon4", config)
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
