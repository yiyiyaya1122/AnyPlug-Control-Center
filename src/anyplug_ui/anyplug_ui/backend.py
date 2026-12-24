"""Workcell API for the UI."""
from collections import deque
from dataclasses import dataclass
from time import monotonic, strftime

from PyQt5.QtCore import QObject, pyqtSignal


STEPS = ("Locate plug", "Grasp", "Locate socket", "Predict", "Approach",
         "Synchronize", "Align", "Contact", "Insert", "Verify", "Release")
CAPTIONS = {
    "joint_jog": "Joint jog", "cartesian_jog": "Cartesian jog",
    "rgb": "RGB stream", "depth": "Depth stream", "point_cloud": "Point cloud",
    "electric": "Electric gripper", "pneumatic": "Pneumatic gripper",
    "vacuum": "Vacuum tool", "wrench": "Six-axis wrench", "speed": "Speed control",
    "linear_axis": "Linear axis", "rotation_axis": "Rotation axis",
}
KINDS = {"arm": "Robot", "tool": "End Effector", "camera": "Camera",
         "force": "Force / torque", "conveyor": "Conveyor", "plc": "PLC"}


@dataclass(frozen=True)
class Device:
    role: str
    kind: str
    model: str
    vendor: str = "—"
    driver: str = "ROS 2"
    joint_names: tuple = ()
    capabilities: tuple = ()
    source: str = ""

    def capability(self, feature):
        entries = dict(self.capabilities)
        return entries.get(feature, "Unknown")


@dataclass(frozen=True)
class Workcell:
    id: str
    devices: tuple
    scene: str = "dynamic_insertion"
    simulated: bool = False


@dataclass(frozen=True)
class ArmReadback:
    mode: str = "unreported"
    status: str = "unavailable"
    native_mode: str = ""
    wrench: tuple = ()
    wrench_source: str = ""


def device(role, kind, model, vendor, *features, joints=(), source="", driver="ROS 2"):
    return Device(role, kind, model, vendor, driver, joint_names=tuple(joints),
                  capabilities=tuple((feature, "Supported") for feature in features),
                  source=source)


class Backend(QObject):
    changed = pyqtSignal()
    inventory_changed = pyqtSignal()
    event_added = pyqtSignal(tuple)
    mode = "Disconnected"
    interactive = False

    def __init__(self):
        super().__init__()
        self.events = deque(maxlen=400)
        self.profile = Workcell("Waiting for workcell", ())
        self.state, self.owner = "Disconnected", "—"
        self.last_rx = None
        self.elapsed = 0.
        self.cycles = 0
        self.step = -1
        self.scene_time = 0.
        self.line_running = False
        self.line_speed = .25
        self.line_pos = 0.
        self.joints, self.tcp, self.tool_position = {}, {}, {}
        self.flange = {}
        self.force_history = {}
        self.health = {}
        self.filter_fault = False
        self.tool_axes = {}
        self.tool_status = {}
        self.joint_rates = {}

    def log(self, level, role, module, message):
        entry = (strftime("%H:%M:%S"), level, role, module, message)
        self.events.append(entry)
        self.event_added.emit(entry)

    def supports(self, role, feature):
        return any(d.role == role and d.capability(feature) == "Supported" for d in self.profile.devices)

    def available(self, role):
        return self.health.get(role) == "Online"

    def arm_readback(self, role):
        state = self.health.get(role)
        status = {"Offline": "disconnected", "Stale": "disconnected", "Fault": "alarm"}.get(state, "unavailable")
        return ArmReadback(status=status)

    def age(self):
        return monotonic() - self.last_rx if self.last_rx is not None else None

    def close(self):
        return None
