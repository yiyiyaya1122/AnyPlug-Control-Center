"""Adapter to the installed AnyPlug ROS 2 stack. No vendor SDK is loaded."""
from collections import deque
from math import degrees, isfinite, pi, sqrt
import json
import os
from pathlib import Path
from threading import Event, Thread
from time import monotonic
from uuid import uuid4

from PyQt5.QtCore import QTimer, pyqtSignal

from .backend import ArmReadback, Backend, Device, Workcell, device

IMAGE = "sensor_msgs/msg/Image"
COMPRESSED = "sensor_msgs/msg/CompressedImage"
CLOUD = "sensor_msgs/msg/PointCloud2"
TASK_ACTION = "/task_action_server"
STATUS_TOPIC = TASK_ACTION + "/_action/status"
TASK_STATE = "/task_status"
TASK_CATALOG = "/anyplug/task_catalog"
RGI_CMD = "/rgi_gripper_rot_driver/end_tool_dahuan_cmd"
TERMINAL_GOALS = {4, 5, 6}
JOINTS = tuple(f"joint{i}" for i in range(1, 8))
PULSA = "dobot_pulsa7"
PULSA_JOINTS = tuple(f"J{i}" for i in range(1, 7))
ARM = "arm_main"
TOOL = "tool_main"

ARM_SERVICE_ROOTS = ("/task_handle_node", "/arm_control_service")
SERVICE_NAMES = {
    "joint": ("ArmToJoint", "arm_to_joint", ARM_SERVICE_ROOTS),
    "pose": ("ArmToPose", "arm_to_pose", ARM_SERVICE_ROOTS),
    "delta": ("ArmMovel", "arm_movel", ARM_SERVICE_ROOTS),
    "tool_delta": ("ArmMovel", "tool_movel", ARM_SERVICE_ROOTS),
    "mode": ("ArmSwitchModel", "arm_switch_model", ARM_SERVICE_ROOTS),
    "reset": ("Trigger", "arm_joint_reset", ("/task_handle_node", "/plug_motion_service")),
    "zero": ("Trigger", "zero_force_torque_sensors", ("/arm",)),
    "flexiv_enable": ("Trigger", "enable", ("/arm",)),
    "flexiv_disable": ("Trigger", "disable", ("/arm",)),
    "stop": ("StopRobot", "stop_robot", ("", "/arm")),
    "rgi": ("ToolDahunnCtrl", "tool_dahunn_ctrl", ("/tool_control_service", "/task_handle_node")),
    "tool_init": ("Trigger", "manual_init", ("/rgi_gripper_rot_driver",)),
    "tool_clear": ("Trigger", "clear_alarm", ("/rgi_gripper_rot_driver",)),
}
DOBOT_SERVICES = {
    "delta": ("/dobot_bringup_ros2/srv/RelMovLUser", "anyplug_interfaces/srv/RelMovLUser"),
    "stop": ("/dobot_bringup_ros2/srv/Stop", "anyplug_interfaces/srv/Stop"),
    "pulsa_joints": ("/dobot_bringup_ros2/srv/RelJointMovJ", "anyplug_interfaces/srv/RelJointMovJ"),
    "pulsa_movl": ("/dobot_bringup_ros2/srv/MovL", "anyplug_interfaces/srv/MovL"),
    "pulsa_movj": ("/dobot_bringup_ros2/srv/MovJ", "anyplug_interfaces/srv/MovJ"),
    "pulsa_speed": ("/dobot_bringup_ros2/srv/VelJ", "anyplug_interfaces/srv/VelJ"),
    "pulsa_enable": ("/dobot_bringup_ros2/srv/EnableRobot", "anyplug_interfaces/srv/EnableRobot"),
    "pulsa_disable": ("/dobot_bringup_ros2/srv/DisableRobot", "anyplug_interfaces/srv/DisableRobot"),
    "pulsa_clear": ("/dobot_bringup_ros2/srv/ClearError", "anyplug_interfaces/srv/ClearError"),
    "pulsa_drag": ("/dobot_bringup_ros2/srv/StartDrag", "anyplug_interfaces/srv/StartDrag"),
    "pulsa_stop_drag": ("/dobot_bringup_ros2/srv/StopDrag", "anyplug_interfaces/srv/StopDrag"),
    "pulsa_global_speed": ("/dobot_bringup_ros2/srv/SpeedFactor", "anyplug_interfaces/srv/SpeedFactor"),
}
PULSA_MAINTENANCE = {
    "pulsa_enable": ("Enable robot", (4,)), "pulsa_disable": ("Disable robot", (5, 6, 7, 8, 10)),
    "pulsa_clear": ("Clear alarm", (9,)),
    "pulsa_drag": ("Start drag", (5,)), "pulsa_stop_drag": ("Stop drag", (6,)),
}
PULSA_DASHBOARD = {*PULSA_MAINTENANCE, "pulsa_global_speed"}
FLEXIV_MAINTENANCE = {"flexiv_enable": "Enable robot", "flexiv_disable": "Disable robot"}
PULSA_MODES = {1: "Initializing", 2: "Brake open", 3: "Powered off", 4: "Disabled",
               5: "Enabled · idle", 6: "Free drive", 7: "Running", 8: "Jogging",
               9: "Alarm", 10: "Paused", 11: "Collision"}
PULSA_STATUS = {1: "initializing", 2: "brakes_open", 3: "powered_off", 4: "disabled",
                5: "enabled_idle", 6: "manual", 7: "running", 8: "jogging",
                9: "alarm", 10: "paused", 11: "collision"}
# Driver RobotStatus.is_enable is true only in idle mode 5. Running and jogging stay enabled.
PULSA_MOTION_MODES = {5, 7, 8}
FLEXIV_MODES = {"cartesian_tracking": "cartesian_tracking", "joint_impedance_tracking": "joint_tracking",
                "free_drive": "free_drive", "plan_execution": "plan_execution",
                "primitive_execution": "primitive_execution", "force_hybrid": "force_control"}
PULSA_POSE_SERVICE = ("/dobot_bringup_ros2/srv/GetPose", "anyplug_interfaces/srv/GetPose")
PULSA_LIMITS_DEG = ((-180., 180.), (-165., 165.), (-160., 160.), (-200., 200.), (-360., 360.), (-360., 360.))


def site_machine_profiles():
    try:
        from anyplug_device_manager.machine_profile import load_machine_profile, machine_yaml_path
        path = machine_yaml_path()
        if not path.is_file():
            return {}
        profiles, _, _ = load_machine_profile(path)
        return profiles
    except (ImportError, OSError, ValueError):
        return {}


def discover_services(services, arm_model):
    """Map one arm model onto the services that model actually exposes."""
    available = {}
    names = SERVICE_NAMES
    if arm_model == PULSA:
        for key, (path, type_) in DOBOT_SERVICES.items():
            if type_ in services.get(path, ()):
                available[key] = (path, type_)
        names = {key: value for key, value in SERVICE_NAMES.items() if key in ("rgi", "tool_init", "tool_clear")}
    for key, (name, suffix, roots) in names.items():
        package = "std_srvs" if name == "Trigger" else "anyplug_interfaces" if key == "stop" else "plug_interface"
        type_ = f"{package}/srv/{name}"
        endpoints = [f"{root}/{suffix}" for root in roots if type_ in services.get(f"{root}/{suffix}", ())]
        if endpoints:
            available[key] = (endpoints[0], type_)
    return available


def joint_targets_deg(text):
    """Parse one copyable line of six absolute joint angles in degrees."""
    parts = text.replace("°", " ").replace(",", " ").split()
    if len(parts) != 6:
        raise ValueError("Enter six joint angles in degrees: j1, j2, j3, j4, j5, j6")
    try:
        return tuple(float(part) for part in parts)
    except ValueError:
        raise ValueError("Joint angles must be numbers in degrees") from None


def pose_targets_mm_deg(text):
    """Parse one copyable line of X,Y,Z millimetres and Rx,Ry,Rz degrees."""
    parts = text.replace("°", " ").replace(",", " ").split()
    if len(parts) != 6:
        raise ValueError("Enter six values: x, y, z mm and rx, ry, rz degrees")
    try:
        values = tuple(float(part) for part in parts)
    except ValueError:
        raise ValueError("Pose values must be numbers: xyz in mm, rxryrz in degrees") from None
    if not all(isfinite(value) for value in values):
        raise ValueError("Pose values must be finite: xyz in mm, rxryrz in degrees")
    if any(abs(value) > 360 for value in values[3:]):
        raise ValueError("rx, ry, rz must be within ±360°")
    return values


def pulsa_joint_deltas(targets_deg, current_rad):
    """Absolute degree targets become RelJointMovJ offsets from the current radian feedback."""
    if len(targets_deg) != 6 or len(current_rad) < 6:
        raise ValueError("Pulsa7 needs six target angles and current joint feedback")
    deltas = []
    for index, (target, now) in enumerate(zip(targets_deg, current_rad[:6])):
        target = float(target)
        low, high = PULSA_LIMITS_DEG[index]
        if not isfinite(target) or not low <= target <= high:
            raise ValueError(f"J{index + 1} must be between {low:.0f}° and {high:.0f}°")
        delta = target - degrees(now)
        if not isfinite(delta):
            raise ValueError(f"J{index + 1} offset is not a finite angle")
        deltas.append(delta)
    return tuple(deltas)


def dobot_offsets(payload):
    """Convert a meter/radian base step to CR RelMovLUser millimeters and degrees."""
    values = tuple(payload)
    if len(values) != 6 or not all(isfinite(number) for number in values):
        raise ValueError("Expected 6 finite Pulsa7 offsets")
    return tuple(values[index] * 1000 if index < 3 else degrees(values[index]) for index in range(6))


def pose_values(pose):
    p, q = pose.position, pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def pulsa_pose(values):
    """Keep the controller's angles in degrees and normalize XYZ from mm to m."""
    if len(values) != 6 or not all(isinstance(value, (int, float)) and isfinite(value) for value in values):
        return None
    return (*(value / 1000. for value in values[:3]), *values[3:])


def pulsa_pose_mm(values):
    """Keep Dobot XYZ in millimetres and Rx,Ry,Rz in degrees for the operator display."""
    if len(values) != 6 or not all(isinstance(value, (int, float)) and isfinite(value) for value in values):
        return None
    return tuple(float(value) for value in values)


def parse_pulsa_pose(reply):
    if reply.res != 0:
        return None
    result = reply.robot_return.strip()
    if not (result.startswith("{") and result.endswith("}")):
        return None
    return pulsa_pose(tuple(float(value) for value in result[1:-1].split(",")))


def parse_pulsa_pose_mm(reply):
    if reply.res != 0:
        return None
    result = reply.robot_return.strip()
    if not (result.startswith("{") and result.endswith("}")):
        return None
    return pulsa_pose_mm(tuple(float(value) for value in result[1:-1].split(",")))


FEEDBACK_LIFETIME = 1.5
# Flexiv cabinet IO publishes at 1 Hz, so the usual 1.5 s window is too tight.
CABINET_LIFETIME = 3.5


def fresh(readbacks, name, now, lifetime=FEEDBACK_LIFETIME):
    item = readbacks.get(name)
    return item[1] if item and now - item[0] < lifetime else None


def pulsa_enabled_for_motion(connected, status_enable, mode):
    """Keep jog controls ready while a Dobot step is running or jogging."""
    if not connected:
        return False
    if status_enable or mode == 5:
        return True
    return mode in PULSA_MOTION_MODES


def pulsa_global_speed_percent(value):
    """Convert Dobot FeedInfo speed_scaling into a 0–100 global speed percent."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not isfinite(number):
        return None
    if 0 <= number <= 1:
        number *= 100
    if not 0 <= number <= 100:
        return None
    return int(round(number))


def wrench_values(values):
    if isinstance(values, (tuple, list)) and len(values) == 6 and all(
            isinstance(value, (int, float)) and isfinite(value) for value in values):
        return tuple(values)
    return ()


def camera_roles(profiles):
    return tuple(role for role, spec in profiles.items()
                 if spec.get("model") in ("realsense_d405", "berxel_100e"))


def camera_topics(graph, roles=()):
    """Match the two installed camera drivers, preferring ordinary raw frames."""
    result = {}
    for role in roles:
        roots = (f"/{role}", f"/{role}/{role}")
        suffixes = (("RGB", ("color/image_rect_raw", "color/image_raw", "color/color_raw")),
                    ("Depth", ("depth/image_rect_raw", "depth/depth_raw")))
        streams = {}
        for stream, names in suffixes:
            candidates = [f"{root}/{name}" for root in roots for name in names]
            raw = next((name for name in candidates if IMAGE in graph.get(name, ())), None)
            compressed = next((name + "/compressed" for name in candidates
                               if COMPRESSED in graph.get(name + "/compressed", ())), None)
            if raw:
                streams[stream] = (raw, IMAGE)
            elif stream == "RGB" and compressed:
                streams[stream] = (compressed, COMPRESSED)
        cloud_names = ("depth/color/points", "berxel_cloudpoint", "depth/points")
        cloud = next((f"{root}/{name}" for root in roots for name in cloud_names
                      if CLOUD in graph.get(f"{root}/{name}", ())), None)
        if cloud:
            streams["Point cloud"] = (cloud, CLOUD)
        result[role] = streams
    return result


def axis_target(axis, value):
    """Use the verified C++ service sentinels, not the differing Python client constants."""
    if axis == "line" and 0 <= value <= 1000:
        return int(value), 10024
    if axis == "rotation" and -90 <= value <= 270:
        return -1, int(value)
    if axis == "stop_rotation":
        return -1, 1024
    raise ValueError("RGI target out of range")


def base_step(axis, sign, millimeters):
    """One base-frame translation. +X is forward, +Y is left, +Z is up."""
    index = {"x": 0, "y": 1, "z": 2}.get(axis)
    distance = float(millimeters)
    if index is None or sign not in (-1, 1) or not isfinite(distance) or not 1 <= distance <= 50:
        raise ValueError("Base step must be ±X/Y/Z and 1–50 mm")
    values = [0.0] * 6
    values[index] = sign * distance / 1000
    return ",".join(f"{value:.6f}" for value in values)


def command_payload(key, entry):
    if (key in ("stop", "zero", "reset", "tool_init", "tool_clear")
            or key in PULSA_MAINTENANCE or key in FLEXIV_MAINTENANCE):
        return ()
    if key == "mode":
        if entry not in ("pose", "joint", "free"):
            raise ValueError("Unknown tracking mode")
        return (entry,)
    if key == "rgi":
        return axis_target(*entry)
    if key == "pulsa_joints":
        speed, *deltas = entry
        speed = int(speed)
        deltas = tuple(float(value) for value in deltas)
        if not 1 <= speed <= 100 or len(deltas) != 6 or any(not isfinite(value) for value in deltas):
            raise ValueError("Joint move must use speed 1–100 and six finite degree offsets")
        return (speed, *deltas)
    if key == "pulsa_global_speed":
        ratio = int(entry[0] if isinstance(entry, (tuple, list)) else entry)
        if not 1 <= ratio <= 100:
            raise ValueError("Global speed must be 1–100")
        return (ratio,)
    if key in ("pulsa_movl", "pulsa_movj"):
        speed, *pose = entry
        speed = int(speed)
        pose = tuple(float(value) for value in pose)
        motion = "MovL" if key == "pulsa_movl" else "MovJ"
        if not 1 <= speed <= 100 or len(pose) != 6 or any(not isfinite(value) for value in pose):
            raise ValueError(f"{motion} must use speed 1–100 and six finite pose values")
        if any(abs(value) > 360 for value in pose[3:]):
            raise ValueError("rx, ry, rz must be within ±360°")
        return (speed, *pose)
    expected = {"joint": 7, "pose": 7, "delta": 6, "tool_delta": 6}[key]
    values = tuple(float(part.strip()) for part in entry.split(","))
    if len(values) != expected or not all(isfinite(number) for number in values):
        raise ValueError(f"Expected {expected} finite values")
    if key == "joint" and any(abs(value) > pi for value in values):
        raise ValueError("Joint targets must be in radians, within ±π")
    if key == "pose":
        norm = sqrt(sum(value*value for value in values[3:]))
        if abs(norm-1) > .01:
            raise ValueError("Enter a normalized XYZW quaternion")
    return values


def allowed(key, controls, task_status, readbacks):
    """Client-side gating complements the original controller safety checks."""
    if not controls:
        return False
    if key == "stop":
        return True
    if key == "rgi_stop":
        tool = readbacks.get("tool")
        return bool(tool and monotonic() - tool[0] < 1.5 and tool[1][2])
    if task_status != "idle":
        return False
    now = monotonic()
    def read(name):
        lifetime = CABINET_LIFETIME if name == "cabinet" else FEEDBACK_LIFETIME
        return fresh(readbacks, name, now, lifetime)

    if key in ("rgi", "tool_init", "tool_clear"):
        cabinet = read("cabinet")
        if cabinet is not None and cabinet[0]:
            return False
        tool = read("tool")
        if tool is None:
            return False
        return key != "rgi" or (tool[2] and tool[3] == 0)
    cabinet = read("cabinet")
    if cabinet is None or cabinet[0]:
        return False
    if key in PULSA_MAINTENANCE:
        return read("dobot_dashboard") is True and read("dobot_mode") in PULSA_MAINTENANCE[key][1]
    if key in FLEXIV_MAINTENANCE:
        return (not cabinet[1]) if key == "flexiv_enable" else bool(cabinet[1])
    if key == "pulsa_global_speed":
        return read("dobot_dashboard") is True
    if key in ("pulsa_joints", "pulsa_movl", "pulsa_movj"):
        return cabinet[1] and read("joint") is not None
    return cabinet[1] and read("joint") is not None and (key != "delta" and key != "tool_delta" or read("tcp") is not None)


class LegacyBackend(Backend):
    """One ROS worker, one selected camera subscription and bounded telemetry mailboxes."""
    legacy = True
    manager_reply = pyqtSignal(str, str, bool, str)

    def __init__(self, controls=False, managed=False):
        super().__init__()
        self.controls = controls
        self.managed = managed
        self.mode = "MANAGED" if managed else "LEGACY · CONTROL" if controls else "LEGACY · PREVIEW"
        self.manager_snapshot = {}
        self.manager_time = None
        self.manager_conflict = False
        self.manager_request = deque(maxlen=1)
        self.manager_results = deque(maxlen=8)
        self.manager_busy = False
        self.manager_deadline = 0.
        self.manager_sequence = 0
        self.manager_active = None
        self.control_role = None
        self.control_requested = False
        self.control_setup_message = ""
        self.task_status = "unknown"
        self.task_status_source = None
        self.task_active = False
        self.task_request = deque(maxlen=1)
        self.task_cancel = Event()
        self.task_message = ""
        self.endpoints = set()
        self.pending = False
        self.stop_pending = False
        self.readbacks = {}
        self.wrench_model = None
        self.camera_sources = camera_topics({})
        self.selected_stream = None
        self.latest_frame = None
        self.frame_mailbox = deque(maxlen=1)
        self.command_mailbox = deque(maxlen=8)
        self.stop_requested = Event()
        self.rgi_stop_requested = Event()
        self.results = deque(maxlen=16)
        self.pulsa_motion_error = ''
        self.pulsa_maintenance_reply = ""
        self.flexiv_maintenance_reply = ""
        self.robot_state_visible = False
        self.stop_worker = Event()
        self.incoming = {}
        self.tool_axes = {}
        self.tool_status = {}
        self.joint_rates = {}
        self.versions = {}
        self.site_profiles = site_machine_profiles()
        self.profile = self.make_profile()
        self.timer = QTimer(self, interval=90)
        self.timer.timeout.connect(self.receive)
        self.timer.start()
        self.thread = Thread(target=self.spin, name="legacy-ros", daemon=True)
        self.thread.start()

    def refresh_site_profiles(self):
        profiles = site_machine_profiles()
        if profiles == self.site_profiles:
            return False
        self.site_profiles = profiles
        return True

    def make_profile(self):
        models = {role: spec["model"] for role, spec in self.site_profiles.items()}
        for item in self.manager_snapshot.get("devices", []):
            if item["id"] in models:
                models[item["id"]] = (item.get("active") or item.get("saved") or {}).get("model") or models[item["id"]]
        devices = []
        for role, spec in self.site_profiles.items():
            model = models.get(role) or spec["model"]
            if role == ARM:
                devices.append(Device(ARM, "arm", PULSA, "DOBOT", "ROS 2", PULSA_JOINTS) if model == PULSA else
                               Device(ARM, "arm", "flexiv_rizon4", "Flexiv", "ROS 2", JOINTS))
            elif role == TOOL:
                devices.append(Device(TOOL, "tool", "RGI", "DH Robotics", "ROS 2",
                                      capabilities=(("linear_axis", "Supported"), ("rotation_axis", "Supported"))))
            elif spec["model"] in ("realsense_d405", "berxel_100e"):
                berxel = model == "berxel_100e"
                streams = self.camera_sources.get(role, {})
                devices.append(device(role, "camera", "100E" if berxel else f"D405 · {role}",
                                      "Berxel" if berxel else "RealSense",
                                      *({"Depth": "depth", "Point cloud": "point_cloud"}.get(name, "rgb")
                                        for name in streams),
                                      driver="ROS 2"))
        return Workcell("all-in-one", tuple(devices))

    def receive(self):
        def new(name):
            item = self.incoming.get(name)
            if item is not None and self.versions.get(name) is not item:
                self.versions[name] = item
                return item
            return None

        if self.refresh_site_profiles():
            self.profile = self.make_profile()
            self.inventory_changed.emit()
        manager = new("manager")
        if manager:
            self.manager_time, self.manager_snapshot = manager
            profile = self.make_profile()
            if profile != self.profile:
                self.profile = profile
                self.inventory_changed.emit()
        while self.manager_results:
            sequence, role, operation, ok, message = self.manager_results.popleft()
            if self.manager_active is None or self.manager_active[0] != sequence:
                continue
            self.manager_active = None
            self.manager_busy = False
            self.log("INFO" if ok else "WARNING", role, operation, message)
            if operation == "control" and role == self.control_role:
                self.control_setup_message = message
            self.manager_reply.emit(role, operation, ok, message)
        if self.manager_busy and monotonic() > self.manager_deadline:
            _, role, operation = self.manager_active
            self.manager_active = None
            self.manager_busy = False
            message = "Device Manager did not respond. Check the current device state before retrying."
            self.log("WARNING", role, operation, message)
            if operation == "control" and role == self.control_role:
                self.control_setup_message = message
            self.manager_reply.emit(role, operation, False, message)

        graph = new("graph")
        if graph:
            sources, endpoints, self.task_status_source = graph[1]
            self.endpoints = endpoints
            if sources != self.camera_sources:
                self.camera_sources = sources
                self.profile = self.make_profile()
                self.inventory_changed.emit()

        if self.task_status_source:
            self.task_status = self.incoming.get(self.task_status_source, (None, "unknown"))[1]
        elif "graph" in self.versions:
            self.task_status = "idle"
        self.prepare_control_services()

        for name in ("joint", "tcp", "cabinet", "tool", "mode", "dobot_dashboard", "dobot_mode",
                     "dobot_speed_scaling", "flexiv_wrench", "dobot_wrench", "flexiv_cabinet",
                     "flexiv_flange", "pulsa_feedback_flange", "pulsa_queried_flange"):
            value = new(name)
            if value:
                self.readbacks[name] = value
                self.last_rx = value[0]

        error = new("error")
        if error:
            self.log("ERROR", "workcell", "ROS", error[1])
        while self.results:
            key, success, message = self.results.popleft()
            if key == "stop":
                self.stop_pending = False
            elif key not in ("rgi_stop", "rgi", "tool_init", "tool_clear"):
                self.pending = bool(self.command_mailbox)
            if key in ("delta", "pulsa_joints", "pulsa_movl", "pulsa_movj") and not success and self.arm_model() == PULSA:
                self.pulsa_motion_error = message
            if key in PULSA_MAINTENANCE:
                self.pulsa_maintenance_reply = f"{PULSA_MAINTENANCE[key][0]} · {message}"
            if key in FLEXIV_MAINTENANCE:
                self.flexiv_maintenance_reply = f"{FLEXIV_MAINTENANCE[key]} · {message}"
            if key == "pulsa_global_speed":
                self.pulsa_maintenance_reply = f"Set global speed · {message}"
            self.log("INFO" if success else "WARNING", "workcell", key, message)

        try:
            self.latest_frame = self.frame_mailbox.pop()
        except IndexError:
            pass
        self.health = {d.role: "Configured" for d in self.profile.devices}
        now = monotonic()
        for name, role in (("joint", ARM), ("tool", TOOL)):
            sample = self.readbacks.get(name)
            if sample and now - sample[0] < 1.5:
                self.health[role] = "Online"
                if name == "joint":
                    self.joints[ARM], velocities, efforts = sample[1]
                    self.joint_rates[ARM] = (velocities, efforts)
                else:
                    line, angle, ready, alarm = sample[1][:4]
                    busy = bool(sample[1][4]) if len(sample[1]) > 4 else False
                    force, speed, rot_force, rot_speed = (sample[1][5:9] if len(sample[1]) >= 9
                                                          else (None, None, None, None))
                    note = sample[1][9] if len(sample[1]) > 9 else ""
                    self.tool_axes[TOOL] = (line, angle)
                    self.tool_position[TOOL] = max(0., min(1., float(line) / 1000.))
                    self.tool_status[TOOL] = {
                        "ready": bool(ready), "busy": busy, "alarm": int(alarm or 0),
                        "force": force, "speed": speed, "rot_force": rot_force, "rot_speed": rot_speed,
                        "note": note or "",
                    }
                    self.health[role] = "Fault" if alarm else "Online" if ready else "Initializing"
            else:
                if name == "joint":
                    self.joints.pop(ARM, None)
                    self.joint_rates.pop(ARM, None)
                else:
                    self.tool_axes.pop(TOOL, None)
                    self.tool_position.pop(TOOL, None)
                    self.tool_status.pop(TOOL, None)
                self.health[role] = "Stale" if sample else "Offline"
        tcp = self.readbacks.get("tcp")
        self.tcp = {ARM: tcp[1][:3]} if tcp and now - tcp[0] < 1.5 else {}
        self.flange = {}
        if self.arm_model() == PULSA:
            flange = fresh(self.readbacks, "pulsa_feedback_flange", now)
            if flange is None:
                flange = fresh(self.readbacks, "pulsa_queried_flange", now)
            if flange is not None and ARM in self.joints:
                self.flange[ARM] = ("Dobot user 0", "Rx,Ry,Rz °", flange)
        else:
            flange = fresh(self.readbacks, "flexiv_flange", now)
            if flange is not None and ARM in self.joints:
                frame, values = flange
                self.flange[ARM] = (frame, "Qx,Qy,Qz,Qw", values)
        for role, sources in self.camera_sources.items():
            current = self.latest_frame
            frame_fresh = current and self.selected_stream and current[0] == self.selected_stream and now - current[1] < 2.
            self.health[role] = "Online" if frame_fresh and self.selected_stream[0] == role else "Publishing" if sources else "Offline"
        if self.managed:
            states = {d["state"] for d in self.manager_snapshot.get("devices", [])}
            if self.manager_conflict:
                self.state = "Device Manager Conflict"
            elif not self.manager_connected():
                self.state = "Manager unavailable"
            elif states & {"Fault", "Failed"}:
                self.state = "Fault"
            elif states & {"Starting", "Stopping", "Restarting"}:
                self.state = "Transitioning"
            elif "Ready" in states:
                self.state = "Ready"
            elif "External" in states:
                self.state = "External"
            else:
                self.state = "Idle"
        else:
            self.state = "Receiving" if any(status in ("Online", "Publishing") for status in self.health.values()) else "Waiting for ROS"
        self.update_wrench_history()
        self.changed.emit()

    def update_wrench_history(self):
        # Both views use the same validated, live feedback as Robot State.
        model = self.arm_model()
        state = self.arm_readback(ARM)
        if not state.wrench:
            self.force_history.pop(ARM, None)
            return
        key = "dobot_wrench" if model == PULSA else "flexiv_wrench"
        stamp = self.readbacks[key][0]
        if model != self.wrench_model:
            self.force_history.pop(ARM, None)
            self.wrench_model = model
        history = self.force_history.setdefault(ARM, deque(maxlen=150))
        if history and stamp <= history[-1][0]:
            return
        while history and stamp - history[0][0] > 12.:
            history.popleft()
        history.append((stamp, state.wrench))

    def camera(self, role, stream):
        request = (role, stream) if role else None
        self.selected_stream = request
        frame = self.latest_frame
        return frame[2] if frame and request == frame[0] and monotonic() - frame[1] < 2 else None

    def manager_connected(self):
        return bool(not self.manager_conflict and self.manager_time is not None and monotonic() - self.manager_time < 3.)

    def managed_device(self, role):
        return next((d for d in self.manager_snapshot.get("devices", []) if d["id"] == role), None)

    def request_manager(self, role, op, model="", configuration=None):
        if not self.manager_connected() or self.manager_busy:
            self.log("WARNING", role, op, "Device Manager unavailable or still processing a request")
            return False
        self.manager_busy = True
        self.manager_deadline = monotonic() + 8.
        self.manager_sequence += 1
        self.manager_active = (self.manager_sequence, role, op)
        self.manager_request.append((self.manager_sequence, role, op, model,
                                     configuration if configuration is not None else {}))
        self.changed.emit()
        return True

    def arm_model(self):
        finder = getattr(self, "managed_device", None)
        device = finder(ARM) if finder else None
        profile = (device or {}).get("active") or (device or {}).get("saved") or {}
        return profile.get("model") or self.site_profiles.get(ARM, {}).get("model") or "flexiv_rizon4"

    def _ros_arm_model(self):
        item = self.incoming.get("manager")
        if not item:
            return self.arm_model()
        device = next((entry for entry in item[1].get("devices", []) if entry["id"] == ARM), None)
        profile = (device or {}).get("active") or (device or {}).get("saved") or {}
        return profile.get("model") or self.site_profiles.get(ARM, {}).get("model") or "flexiv_rizon4"

    def arm_control_reason(self):
        pulsa = LegacyBackend.arm_model(self) == PULSA
        if pulsa:
            mode = LegacyBackend.pulsa_mode(self)
            if mode == 9:
                return "Pulsa7 reports an alarm. Resolve its cause, then use Clear alarm."
            if mode == 6:
                return "Pulsa7 is in free drag. Move the arm by hand, then use Stop drag."
            dashboard = self.readbacks.get("dobot_dashboard")
            if dashboard and monotonic() - dashboard[0] < 1.5 and not dashboard[1]:
                return "Pulsa7 control not ready. Confirm TCP/IP remote mode and check Driver logs (port 29999)."
            if getattr(self, "pulsa_motion_error", ""):
                return self.pulsa_motion_error
        cabinet = self.readbacks.get("cabinet")
        if not cabinet or monotonic() - cabinet[0] >= CABINET_LIFETIME:
            return "No recent Pulsa7 status" if pulsa else "No recent Flexiv cabinet safety feedback"
        if cabinet[1][0]:
            return "Hardware E-stop active. Check the physical safety circuit."
        if not cabinet[1][1]:
            return (("Pulsa7 is disabled. Use Enable robot." if mode == 4 else
                     "Pulsa7 requires enabled, idle feedback before jogging.") if pulsa else
                    "Flexiv is disabled. Use Enable robot.")
        if not self.controls:
            return "Read-only session. Start Control Center with ./help/start.sh."
        if self.task_status != "idle":
            return "Automatic task active or idle state unknown."
        if self.task_busy():
            return "Waypoint task active."
        motion = {"delta", "pulsa_joints", "pulsa_movl", "pulsa_movj"} if pulsa else {"joint", "pose", "delta", "tool_delta", "mode"}
        if not self.endpoints & motion:
            if pulsa:
                return "Pulsa7 RelMovLUser is unavailable. Check the Dobot driver log."
            control = self.manager_snapshot.get("control", {})
            message = control.get("message") if control.get("running") else None
            return message or self.control_setup_message or "Motion services unavailable. Check task_handle and Driver logs."
        if self.pending:
            return "Waiting for a legacy service reply."
        return ("Commands go to Pulsa7. Pose targets use MovL or MovJ; base steps use RelMovLUser; joint angles use RelJointMovJ." if pulsa else
                "Commands go to the legacy ROS services. Review the event log for controller replies.")

    def pulsa_mode(self):
        return fresh(self.readbacks, "dobot_mode", monotonic())

    def pulsa_global_speed(self):
        return pulsa_global_speed_percent(fresh(self.readbacks, "dobot_speed_scaling", monotonic()))

    def arm_readback(self, role):
        if role != ARM:
            return super().arm_readback(role)
        now = monotonic()
        if self.arm_model() == PULSA:
            if not self.available(role):
                return super().arm_readback(role)
            raw = fresh(self.readbacks, "dobot_mode", now)
            wrench = fresh(self.readbacks, "dobot_wrench", now) or ()
            # RobotMode reports execution state but does not identify a joint or Cartesian jog.
            return ArmReadback("free_drive" if raw == 6 else "unreported",
                               PULSA_STATUS.get(raw, "unavailable"),
                               f"RobotMode {raw}" if raw is not None else "", wrench,
                               "Six-axis sensor · raw")

        raw = (fresh(self.readbacks, "mode", now) or "").strip()
        cabinet = fresh(self.readbacks, "flexiv_cabinet", now, CABINET_LIFETIME)
        emergency_stop = raw.lower() == "estop" or (cabinet and cabinet[0])
        if not self.available(role):
            return ArmReadback(status="estop", native_mode=raw) if emergency_stop else super().arm_readback(role)
        status = "unavailable"
        if emergency_stop:
            status = "estop"
        elif raw.lower() == "stopped":
            status = "stopped"
        elif cabinet is not None:
            status = "enabled" if cabinet[1] else "disabled"
        wrench = fresh(self.readbacks, "flexiv_wrench", now) or ()
        return ArmReadback(FLEXIV_MODES.get(raw.lower(), "unreported"), status, raw, wrench, "Controller feedback")

    def task_busy(self):
        return self.task_active or self.task_status == "busy"

    def task_available(self):
        item = self.incoming.get("task_available")
        return bool(item and item[1])

    def task_catalog(self):
        item = self.incoming.get("task_catalog")
        return item[1] if self.task_available() and item else ()

    def task_ready(self):
        return (self.controls and not self.manager_conflict and self.task_available() and self.task_status == "idle"
                and not self.task_active and not self.pending and not self.stop_pending)

    def start_task(self, task_id):
        if not self.task_ready() or task_id not in self.task_catalog():
            return False
        self.task_active = True
        self.task_message = f"Submitting {task_id}"
        self.task_request.append(task_id)
        self.changed.emit()
        return True

    def cancel_task(self):
        if self.controls and self.task_busy():
            self.task_cancel.set()

    def set_control_page(self, page):
        role = {"Robot": ARM, "End Effector": TOOL}.get(page)
        if self.control_role != role:
            self.control_role = role
            self.control_requested = False
            self.control_setup_message = ""

    def prepare_control_services(self):
        role = self.control_role
        if not (role and self.controls and self.managed and self.manager_connected()):
            return
        device = self.managed_device(role)
        if not device or device["state"] != "Ready":
            self.control_requested = False
            return
        if role == ARM and self.arm_model() == PULSA:
            return
        endpoint = "joint" if role == ARM else "rgi"
        control_key = "control" if role == ARM else "tool_control"
        if (self.control_requested or endpoint in self.endpoints or self.manager_busy
                or self.task_status != "idle" or self.task_busy()
                or self.manager_snapshot.get(control_key, {}).get("running")):
            return
        self.control_requested = self.request_manager(role, "control")

    def ready(self, key):
        if key in PULSA_DASHBOARD and self.arm_model() != PULSA:
            return False
        if key in FLEXIV_MAINTENANCE and self.arm_model() == PULSA:
            return False
        role = TOOL if key in ("rgi", "tool_init", "tool_clear", "rgi_stop") else ARM
        device = self.managed_device(role) if self.managed else None
        managed_ok = not self.managed or key in ("stop", "rgi_stop") or (
            self.manager_connected() and device is not None and device["state"] in ("Ready", "External")
        )
        return managed_ok and key in self.endpoints and (key in ("stop", "rgi_stop") or
                (not self.stop_pending and not self.task_busy())) and allowed(
            key, self.controls, self.task_status, self.readbacks
        )

    def execute(self, key, entry=None):
        if not self.ready(key):
            self.log("WARNING", "workcell", key, "Command blocked: check device readiness, feedback and task status")
            return False
        if key == "rgi_stop":
            self.rgi_stop_requested.set()
            return True
        try:
            payload = command_payload(key, entry)
        except (ValueError, KeyError) as error:
            self.log("WARNING", "workcell", key, str(error))
            return False
        if key == "stop":
            self.cancel_task()
            if self.command_mailbox:
                self.command_mailbox.clear()
                self.pending = False
            self.stop_pending = True
            self.stop_requested.set()
        else:
            if key not in ("rgi", "tool_init", "tool_clear"):
                self.pending = True
            if key in ("delta", "pulsa_joints", "pulsa_movl", "pulsa_movj"):
                self.pulsa_motion_error = ""
            if key in PULSA_MAINTENANCE:
                self.pulsa_maintenance_reply = f"{PULSA_MAINTENANCE[key][0]} · waiting for controller reply"
            if key in FLEXIV_MAINTENANCE:
                self.flexiv_maintenance_reply = f"{FLEXIV_MAINTENANCE[key]} · waiting for controller reply"
            if key == "pulsa_global_speed":
                self.pulsa_maintenance_reply = "Set global speed · waiting for controller reply"
            self.command_mailbox.append((key, payload))
        self.changed.emit()
        return True

    def spin(self):
        try:
            import rclpy
            from action_msgs.msg import GoalStatusArray
            from action_msgs.srv import CancelGoal
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
            from rosidl_runtime_py.utilities import get_message, get_service
            from sensor_msgs.msg import CompressedImage, Image, JointState, PointCloud2
            from std_msgs.msg import Int32MultiArray, String

            context = Context()
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("anyplug_legacy_console", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            in_flight = False

            def record(key, value):
                nonlocal in_flight
                if key == "result":
                    in_flight = False
                    self.results.append(value)
                else:
                    self.incoming[key] = (monotonic(), value)

            def subscribe(key, type_, topic, convert):
                try:
                    message = get_message(type_)
                except (ImportError, AttributeError):
                    record("error", f"Missing {type_}; source the old AnyPlug install before the new overlay")
                    return
                def callback(msg):
                    value = convert(msg)
                    if value is not None:
                        record(key, value)
                node.create_subscription(message, topic, callback, qos_profile_sensor_data)

            def flexiv_only(value):
                return None if self._ros_arm_model() == PULSA else value

            def flexiv_tcp(message):
                if self._ros_arm_model() == PULSA:
                    return None
                record("flexiv_wrench", wrench_values(tuple(getattr(message, "wrench_tcp", ()))))
                return pose_values(message.pose)

            def flexiv_cabinet(message):
                state = flexiv_only((message.is_estop, message.is_enable))
                if state is not None:
                    record("flexiv_cabinet", state)
                return state

            subscribe("joint", "anyplug_interfaces/msg/FlexivJointState", "/robot/feedback_arm_joint",
                      lambda m: flexiv_only((tuple(m.position), tuple(m.velocity), tuple(m.effort))))
            subscribe("tcp", "anyplug_interfaces/msg/FlexivTcpState", "/robot/feedback_arm_tcp", flexiv_tcp)
            subscribe("flexiv_flange", "geometry_msgs/msg/PoseStamped", "/robot/feedback_arm_flange",
                      lambda m: flexiv_only((m.header.frame_id, pose_values(m.pose))))
            subscribe("cabinet", "anyplug_interfaces/msg/FlexivState", "/cabinet/io_stat", flexiv_cabinet)
            def pulsa_only(kind, value):
                if self._ros_arm_model() == PULSA:
                    record(kind, value)
            node.create_subscription(JointState, "/joint_states_robot",
                                     lambda m: pulsa_only("joint", (tuple(m.position), tuple(m.velocity), tuple(m.effort))),
                                     qos_profile_sensor_data)
            def watch_pulsa(type_, topic, accept):
                try:
                    message = get_message(type_)
                except (ImportError, AttributeError):
                    record("error", f"Missing {type_}; source install/dobot/local_setup.bash before the control center")
                    return
                node.create_subscription(message, topic, accept, qos_profile_sensor_data)
            def refresh_pulsa_cabinet():
                link = self.incoming.get("dobot_link")
                if not link:
                    return
                connected, idle = link[1]
                mode_item = self.incoming.get("dobot_mode")
                mode = mode_item[1] if mode_item else None
                record("cabinet", (False, pulsa_enabled_for_motion(connected, idle, mode)))

            def pulsa_status(msg):
                if self._ros_arm_model() == PULSA:
                    connected, idle = bool(msg.is_connected), bool(msg.is_enable)
                    record("dobot_dashboard", connected)
                    record("dobot_link", (connected, idle))
                    refresh_pulsa_cabinet()

            watch_pulsa("anyplug_interfaces/msg/RobotStatus", "/dobot_msgs/msg/RobotStatus", pulsa_status)
            watch_pulsa("anyplug_interfaces/msg/ToolVectorActual", "/dobot_msgs/msg/ToolVectorActual",
                        lambda m: pulsa_only("tcp", (m.x / 1000., m.y / 1000., m.z / 1000.)))
            feed_due = 0.

            def pulsa_feed(msg):
                nonlocal feed_due
                now = monotonic()
                if now < feed_due or self._ros_arm_model() != PULSA:
                    return
                feed_due = now + .1
                try:
                    values = json.loads(msg.data)
                    record("dobot_mode", int(values["robot_mode"]))
                    refresh_pulsa_cabinet()
                    record("dobot_speed_scaling", values.get("speed_scaling"))
                    # TCP_force is estimated from joint currents, not the external sensor.
                    wrench = wrench_values(values.get("SixForceValue")) if values.get("SixForceOnline") == 1 else ()
                    record("dobot_wrench", wrench)
                    # The extended feedback layout omits the coordinate-system IDs.
                    default_frames = values.get("userCoordinate") == values.get("toolCoordinate") == 0
                    record("pulsa_feedback_flange", pulsa_pose_mm(values["tool_vector_actual"]) if default_frames else None)
                except (KeyError, TypeError, ValueError):
                    return

            node.create_subscription(String, "/dobot_bringup_ros2/msg/FeedInfo", pulsa_feed,
                                     QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability))
            subscribe("mode", "std_msgs/msg/String", "/robot/status_mode", lambda m: flexiv_only(m.data))
            subscribe("tool", "anyplug_interfaces/msg/RgiState", "/rgi_gripper_rot_driver/end_tool_dahuan_state_all",
                      lambda m: (m.pos, m.rot_deg, m.ready, m.alarm, m.busy, m.force, m.speed,
                                 m.rot_force, m.rot_speed, m.note))
            task_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(GoalStatusArray, STATUS_TOPIC,
                                     lambda m: record("task_action_state", "busy" if any(
                                         goal.status not in TERMINAL_GOALS for goal in m.status_list) else "idle"),
                                     task_qos)
            from anyplug_interfaces.msg import TaskStatus
            subscribe("dpi_status", "anyplug_interfaces/msg/DpiStatus", "/dpi/live/status",
                      lambda m: (m.stage, m.active, m.state, m.detail))
            node.create_subscription(TaskStatus, TASK_STATE,
                                     lambda m: record("task_server_state", "idle" if m.task_status in (0, 2, 3)
                                                      else "busy"), task_qos)

            def task_source():
                if node.count_publishers(TASK_STATE):
                    return "task_server_state"
                return "task_action_state" if node.count_publishers(STATUS_TOPIC) else None

            def ros_task_status():
                source = task_source()
                return self.incoming.get(source, (None, "unknown"))[1] if source else "idle"

            manager_client = None
            task_client = None
            task_handle = None
            if self.managed:
                from anyplug_interfaces.action import DoTask
                from anyplug_interfaces.msg import TaskCatalog
                from rclpy.action import ActionClient

                task_client = ActionClient(node, DoTask, TASK_ACTION)
                cancel_client = node.create_client(CancelGoal, TASK_ACTION + "/_action/cancel_goal")
                node.create_subscription(TaskCatalog, TASK_CATALOG,
                                         lambda m: record("task_catalog", tuple(m.task_ids)), task_qos)

                def task_finished(message):
                    nonlocal task_handle
                    self.task_message = message
                    self.task_active = False
                    self.task_cancel.clear()
                    task_handle = None

                def task_update(message):
                    update = message.feedback
                    prefix = f"Step {update.step_index} · " if update.step_index >= 0 else ""
                    self.task_message = prefix + update.message

                def task_result(future):
                    try:
                        result = future.result().result
                        task_finished(result.message)
                    except Exception as error:
                        task_finished(str(error))

                def task_accepted(future):
                    nonlocal task_handle
                    try:
                        handle = future.result()
                        if not handle.accepted:
                            task_finished("Task rejected. Check the task catalog and current execution state.")
                            return
                        task_handle = handle
                        handle.get_result_async().add_done_callback(task_result)
                    except Exception as error:
                        task_finished(str(error))

                from anyplug_interfaces.srv import ManageDevice
                manager_client = node.create_client(ManageDevice, "/anyplug/device_manager/manage")
                status_topic = "/anyplug/device_manager/status"

                def manager_blocked():
                    if node.count_publishers(status_topic) > 1:
                        self.manager_conflict = True
                    return self.manager_conflict

                def receive_manager(message):
                    try:
                        snapshot = json.loads(message.data)
                        # Freeze the last good inventory. Recover only on a fresh
                        # snapshot from a single publisher after discovery settles.
                        if node.count_publishers(status_topic) != 1 or snapshot.get("manager_conflict"):
                            self.manager_conflict = True
                            return
                        record("manager", snapshot)
                        self.manager_conflict = False
                    except ValueError as error:
                        record("error", str(error))
                node.create_subscription(String, status_topic, receive_manager,
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            clients = {}
            rgi_stop_pub = node.create_publisher(Int32MultiArray, RGI_CMD, 1) if self.controls else None
            graph_due, camera_sub, camera_key = 0., None, None
            available = {}
            sources = {}
            has_pose_service = False
            pose_call, pose_due = None, 0.
            while not self.stop_worker.is_set() and context.ok():
                executor.spin_once(timeout_sec=.045)
                now = monotonic()
                if manager_client is not None:
                    try:
                        sequence, role, op, model, config = self.manager_request.popleft()
                    except IndexError:
                        pass
                    else:
                        if manager_blocked():
                            self.manager_results.append((sequence, role, op, False, "Device Manager Conflict"))
                        elif manager_client.service_is_ready():
                            request = ManageDevice.Request(device_id=role, operation=op, model=model,
                                                           configuration_json=config if op == "import" else json.dumps(config))
                            def received(future, ticket=sequence, selected=role, operation=op):
                                try:
                                    response = future.result()
                                    self.manager_results.append((ticket, selected, operation, response.accepted, response.message))
                                except Exception as error:
                                    self.manager_results.append((ticket, selected, operation, False, str(error)))
                            manager_client.call_async(request).add_done_callback(received)
                        else:
                            self.manager_results.append((sequence, role, op, False, "Device Manager service is unavailable"))
                if task_client is not None:
                    try:
                        task_id = self.task_request.popleft()
                    except IndexError:
                        pass
                    else:
                        if self.task_cancel.is_set():
                            task_finished("Canceled before submission")
                        elif manager_blocked():
                            task_finished("Device Manager Conflict")
                        elif (task_client.server_is_ready() and not self.pending and not self.stop_pending
                              and ros_task_status() == "idle"):
                            request = DoTask.Goal(task_uuid=str(uuid4()))
                            request.header.frame_id = task_id
                            request.header.stamp = node.get_clock().now().to_msg()
                            task_client.send_goal_async(
                                request, feedback_callback=task_update).add_done_callback(task_accepted)
                        else:
                            task_finished("Task server unavailable or another command is active")
                    if self.task_cancel.is_set() and (task_handle is not None or ros_task_status() == "busy"):
                        if cancel_client.service_is_ready():
                            self.task_cancel.clear()
                            cancel_client.call_async(CancelGoal.Request())
                if now >= graph_due:
                    if self.managed:
                        manager_blocked()
                    if task_client is not None:
                        available_task_server = task_client.server_is_ready()
                        record("task_available", available_task_server)
                        if not available_task_server and not node.count_publishers(TASK_CATALOG):
                            record("task_catalog", ())
                            if self.task_active:
                                task_finished("Task server disconnected. Verify device state.")

                    sources = camera_topics(dict(node.get_topic_names_and_types()), camera_roles(self.site_profiles))
                    services = dict(node.get_service_names_and_types())
                    available = discover_services(services, self._ros_arm_model()) if self.controls else {}
                    pose_path, pose_type = PULSA_POSE_SERVICE
                    has_pose_service = pose_type in services.get(pose_path, ())
                    keys = set(available)
                    if rgi_stop_pub is not None and rgi_stop_pub.get_subscription_count() > 0:
                        keys.add("rgi_stop")
                    record("graph", (sources, keys, task_source()))
                    graph_due = now + .7

                selection = self.selected_stream
                target = sources.get(selection[0], {}).get(selection[1]) if selection else None
                if camera_key != (selection, target):
                    if camera_sub is not None:
                        node.destroy_subscription(camera_sub)
                        camera_sub = None
                    if target:
                        topic, kind = target
                        def frame(msg, source=selection):
                            self.frame_mailbox.append((source, monotonic(), msg))
                        message_type = {IMAGE: Image, COMPRESSED: CompressedImage, CLOUD: PointCloud2}[kind]
                        camera_sub = node.create_subscription(
                            message_type, topic, frame,
                            QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability),
                        )
                    camera_key = (selection, target)

                if self.rgi_stop_requested.is_set():
                    self.rgi_stop_requested.clear()
                    if (rgi_stop_pub and rgi_stop_pub.get_subscription_count() > 0
                            and allowed("rgi_stop", self.controls, "unknown", self.incoming)):
                        rgi_stop_pub.publish(Int32MultiArray(data=list(axis_target("stop_rotation", 0))))
                        record("result", ("rgi_stop", True, "Stop sent to RGI driver; check rotation feedback"))
                    else:
                        record("result", ("rgi_stop", False, "RGI stop not sent: driver or fresh feedback unavailable"))
                if self.stop_requested.is_set():
                    self.stop_requested.clear()
                    self.request(node, clients, get_service, available, record, "stop", ())
                elif pose_call is not None:
                    client, future, deadline = pose_call
                    if future.done():
                        pose_call = None
                        try:
                            pose = parse_pulsa_pose_mm(future.result())
                        except (TypeError, ValueError, RuntimeError):
                            pose = None
                        if pose is not None and self._ros_arm_model() == PULSA:
                            record("pulsa_queried_flange", pose)
                        pose_due = now + (1. if pose is not None else 4.)
                    elif now >= deadline:
                        client.remove_pending_request(future)
                        pose_call, pose_due = None, now + 4.
                elif (self.robot_state_visible and has_pose_service and now >= pose_due
                      and self._ros_arm_model() == PULSA and self.task_status == "idle"
                      and not self.pending and not self.task_busy()
                      and fresh(self.incoming, "dobot_dashboard", now) is True
                      and fresh(self.incoming, "dobot_mode", now) in (4, 5)
                      and fresh(self.incoming, "pulsa_feedback_flange", now) is None):
                    # GetPose shares the dashboard with motion commands, so poll only at idle.
                    try:
                        if self._service_ready(node, clients, get_service, PULSA_POSE_SERVICE):
                            path, type_ = PULSA_POSE_SERVICE
                            client = clients[path]
                            future = client.call_async(get_service(type_).Request(user=0, tool=0))
                            pose_call = (client, future, now + 2.5)
                    except (ImportError, AttributeError, RuntimeError):
                        pass
                    pose_due = now + 1.
                if in_flight:
                    continue
                try:
                    key, payload = self.command_mailbox.popleft()
                except IndexError:
                    continue
                in_flight = True
                status = ros_task_status()
                item = self.incoming.get("manager")
                role = TOOL if key in ("rgi", "tool_init", "tool_clear") else ARM
                managed_ok = not self.managed or (
                    not manager_blocked() and item and monotonic() - item[0] < 3. and any(
                        d["id"] == role and d["state"] in ("Ready", "External")
                        for d in item[1].get("devices", []))
                )
                model_ok = ((key not in PULSA_DASHBOARD or self._ros_arm_model() == PULSA)
                            and (key not in FLEXIV_MAINTENANCE or self._ros_arm_model() != PULSA))
                if managed_ok and model_ok and not self.stop_pending and not self.task_busy() and allowed(
                        key, self.controls, status, self.incoming):
                    self.request(node, clients, get_service, available, record, key, payload)
                else:
                    record("result", (key, False, "Readiness changed before dispatch"))
            executor.shutdown()
            node.destroy_node()
            context.try_shutdown()
        except Exception as error:
            self.incoming["error"] = (monotonic(), str(error))

    @staticmethod
    def _service_ready(node, clients, get_service, endpoint):
        path, type_ = endpoint
        if path not in clients:
            clients[path] = node.create_client(get_service(type_), path)
        return clients[path].service_is_ready()

    @staticmethod
    def _pulsa_message(reply):
        if reply.res == 0:
            return True, "Pulsa7 controller accepted the command"
        if reply.res == -32001:
            return False, "Pulsa7 did not confirm the command. Verify arm position before retrying."
        if reply.res == -32002:
            return False, "Pulsa7 command channel unavailable. Check TCP/IP remote mode."
        return False, f"Pulsa7 controller rejected the command (code {reply.res})"

    @staticmethod
    def _send_pulsa(node, clients, get_service, endpoint, record, key, payload, then=None):
        path, type_ = endpoint
        result_key = "pulsa_joints"
        try:
            if not LegacyBackend._service_ready(node, clients, get_service, endpoint):
                record("result", (result_key, False, "Waiting for legacy service discovery; retry"))
                return
            req = get_service(type_).Request()
            if key == "pulsa_speed":
                req.r = int(payload[0])
            else:
                req.a, req.b, req.c, req.d, req.e, req.f = payload
                req.param_value = []

            def done(future):
                try:
                    accepted, message = LegacyBackend._pulsa_message(future.result())
                    if accepted and then:
                        then()
                        return
                    record("result", (result_key, accepted, message))
                except Exception as error:
                    record("result", (result_key, False, str(error)))

            clients[path].call_async(req).add_done_callback(done)
        except Exception as error:
            record("result", (result_key, False, str(error)))

    @staticmethod
    def request(node, clients, get_service, available, record, key, payload):
        if key not in available:
            record("result", (key, False, "Legacy service unavailable"))
            return
        path, type_ = available[key]
        try:
            cls = get_service(type_)
            if path not in clients:
                clients[path] = node.create_client(cls, path)
            client = clients[path]
            if not client.service_is_ready():
                record("result", (key, False, "Waiting for legacy service discovery; retry"))
                return
            if key == "pulsa_joints":
                speed, deltas = int(payload[0]), payload[1:]
                joint_call = (path, type_)

                def send_joints():
                    LegacyBackend._send_pulsa(node, clients, get_service, joint_call, record, key, deltas)

                speed_call = available.get("pulsa_speed")
                if speed_call and LegacyBackend._service_ready(node, clients, get_service, speed_call):
                    LegacyBackend._send_pulsa(
                        node, clients, get_service, speed_call, record, "pulsa_speed", (speed,), send_joints)
                else:
                    send_joints()
                return
            req = cls.Request()
            if key == "joint":
                req.position = list(payload)
            elif key == "pose":
                (req.target_pose.position.x, req.target_pose.position.y, req.target_pose.position.z,
                 req.target_pose.orientation.x, req.target_pose.orientation.y, req.target_pose.orientation.z,
                 req.target_pose.orientation.w) = payload
            elif key == "delta" and type_.endswith("RelMovLUser"):
                req.a, req.b, req.c, req.d, req.e, req.f = dobot_offsets(payload)
                req.param_value = ["user=0"]
            elif key == "pulsa_global_speed":
                req.ratio = int(payload[0])
            elif key in ("pulsa_movl", "pulsa_movj"):
                speed, pose = int(payload[0]), payload[1:]
                req.mode = False
                req.a, req.b, req.c, req.d, req.e, req.f = pose
                req.param_value = ["user=0", "tool=0", f"v={speed}"]
            elif key in ("delta", "tool_delta"):
                req.xyz_rxryrz = list(payload)
            elif key == "mode":
                req.model = payload[0]
            elif key == "rgi":
                req.grip_position, req.rot_degree = payload
                req.position_tolerance, req.rotation_tolerance = 10, 2
            reply_future = client.call_async(req)
            timer = None
            timeout = (3. if key == "stop" or key in PULSA_DASHBOARD else
                       20. if key in FLEXIV_MAINTENANCE else
                       40. if key == "zero" else
                       15. if key in ("mode", "reset") else
                       25. if key in ("joint", "pose", "delta", "tool_delta") else None)
            if timeout is not None:
                def expired():
                    if not reply_future.done():
                        client.remove_pending_request(reply_future)
                        node.destroy_timer(timer)
                        detail = ("No stop acknowledgement. Check robot feedback." if key == "stop" else
                                  "No controller reply. Check the reported mode before retrying.")
                        record("result", (key, False, detail))

                timer = node.create_timer(timeout, expired)

            def done(future):
                if timer is not None:
                    node.destroy_timer(timer)
                try:
                    reply = future.result()
                    if key in PULSA_MAINTENANCE:
                        accepted, message = LegacyBackend._pulsa_message(reply)
                        if accepted:
                            message = "Accepted. Waiting for controller mode feedback."
                        else:
                            message = f"{message} [res={reply.res}]" if reply.res in (-32001, -32002) else message
                        record("result", (key, accepted, message))
                    elif key == "pulsa_global_speed":
                        accepted, message = LegacyBackend._pulsa_message(reply)
                        if accepted:
                            message = f"Accepted. Global speed is {payload[0]}%."
                        else:
                            message = f"{message} [res={reply.res}]" if reply.res in (-32001, -32002) else message
                        record("result", (key, accepted, message))
                    elif hasattr(reply, "res") and not hasattr(reply, "success"):
                        accepted, message = LegacyBackend._pulsa_message(reply)
                        record("result", (key, accepted, message))
                    else:
                        record("result", (key, reply.success, reply.message or "Legacy service replied"))
                except Exception as error:
                    record("result", (key, False, str(error)))
            reply_future.add_done_callback(done)
        except Exception as error:
            record("result", (key, False, str(error)))

    def close(self):
        self.timer.stop()
        self.command_mailbox.clear()
        self.stop_worker.set()
        self.thread.join(timeout=1)
