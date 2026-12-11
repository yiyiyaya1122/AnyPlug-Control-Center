"""Workcell API for the UI. Mock commands are confined to this process."""
from collections import deque
from dataclasses import dataclass
from math import sin, cos, pi
from pathlib import Path
from threading import Event as ThreadEvent, Thread
from time import monotonic, strftime

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
import yaml


STEPS = ("Locate plug", "Grasp", "Locate socket", "Predict", "Approach",
         "Synchronize", "Align", "Contact", "Insert", "Verify", "Release")
CAPTIONS = {
    "joint_jog": "Joint jog", "cartesian_jog": "Cartesian jog",
    "rgb": "RGB stream", "depth": "Depth stream", "point_cloud": "Point cloud",
    "electric": "Electric gripper", "pneumatic": "Pneumatic gripper",
    "vacuum": "Vacuum tool", "wrench": "Six-axis wrench", "speed": "Speed control",
    "linear_axis": "Linear axis", "rotation_axis": "Rotation axis",
}
KINDS = {"arm": "Robot", "tool": "End effector", "camera": "Camera",
         "force": "Force / torque", "conveyor": "Conveyor", "plc": "PLC"}


@dataclass(frozen=True)
class Device:
    role: str
    kind: str
    model: str
    vendor: str = "—"
    driver: str = "mock"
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


def device(role, kind, model, vendor, *features, joints=(), source=""):
    return Device(role, kind, model, vendor, joint_names=tuple(joints),
                  capabilities=tuple((feature, "Supported") for feature in features),
                  source=source)


def fixtures():
    flexiv = device("arm_main", "arm", "flexiv_rizon4", "Flexiv",
                    "joint_jog", "cartesian_jog", joints=[f"joint{i}" for i in range(1, 8)])
    dobot = device("arm_main", "arm", "dobot_pulsa7", "DOBOT",
                   "joint_jog", "cartesian_jog", joints=[f"J{i}" for i in range(1, 7)])
    rgbd = device("camera_wrist", "camera", "D405", "RealSense", "rgb", "depth", "point_cloud")
    wrist_rgb = device("camera_wrist", "camera", "RGB", "Mock", "rgb")
    global_rgb = device("camera_global", "camera", "UVC RGB", "Mock", "rgb")
    electric = device("tool_main", "tool", "RGI", "DH Robotics", "electric", "linear_axis", "rotation_axis")
    pneumatic = device("tool_main", "tool", "Pneumatic", "Mock", "pneumatic")
    vacuum = device("tool_main", "tool", "Vacuum", "Mock", "vacuum")
    external = device("ft_external", "force", "6-axis F/T", "Mock", "wrench", source="external_ft_sensor")
    estimate = device("ft_estimate", "force", "Estimated TCP wrench", "Mock", "wrench",
                      source="joint_torque_estimation")
    simulated = device("ft_sim", "force", "Simulation wrench", "Mock", "wrench", source="simulation_ft")
    line = (
        device("conveyor_upper", "conveyor", "Upper · socket", "Mock", "speed"),
        device("conveyor_lower", "conveyor", "Lower · washer", "Mock", "speed"),
        device("plc_main", "plc", "Workcell PLC", "Mock"),
    )
    return {profile.id: profile for profile in (
        Workcell("mock_flexiv", (flexiv, electric, rgbd, global_rgb, external, estimate, *line)),
        Workcell("mock_dobot", (dobot, pneumatic, wrist_rgb, global_rgb, estimate, *line)),
        Workcell("mock_sim_fixture", (dobot, vacuum, rgbd, global_rgb, simulated, *line), simulated=True),
    )}


def save_profile(path, profile):
    with Path(path).open("w", encoding="utf-8") as file:
        yaml.safe_dump({
            "id": profile.id, "mode": "mock", "scene": profile.scene, "simulated": profile.simulated,
            "devices": {
                d.role: dict(kind=d.kind, model=d.model, vendor=d.vendor, driver=d.driver,
                             joint_names=list(d.joint_names), source=d.source,
                             capabilities=dict(d.capabilities))
                for d in profile.devices
            },
        }, file, sort_keys=False)


def read_profile(path):
    try:
        profile = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ValueError(f"Invalid workcell YAML: {error}") from error
    if not isinstance(profile, dict) or profile.get("mode") != "mock":
        raise ValueError("The UI fixture must use mode: mock")
    if not isinstance(profile.get("id"), str) or not profile["id"].strip():
        raise ValueError("The fixture needs a workcell ID")
    entries = profile.get("devices")
    if not isinstance(entries, dict) or not entries:
        raise ValueError("The fixture needs devices keyed by role")
    devices = []
    for role, entry in entries.items():
        if not isinstance(role, str) or not role.strip() or not isinstance(entry, dict):
            raise ValueError("Every device must have a role and configuration")
        kind, model = entry.get("kind"), entry.get("model")
        if not isinstance(kind, str) or kind not in KINDS or not isinstance(model, str) or not model.strip() or entry.get("driver", "mock") != "mock":
            raise ValueError(f"{role}: expected a known kind, model and Mock driver")
        joints, capabilities = entry.get("joint_names", []), entry.get("capabilities", {})
        if not isinstance(joints, list) or not all(isinstance(n, str) and n.strip() for n in joints):
            raise ValueError(f"{role}: invalid joint names")
        if kind == "arm" and (not joints or len(set(joints)) != len(joints)):
            raise ValueError(f"{role}: arm requires unique joint names")
        if not isinstance(capabilities, dict) or any(
            key not in CAPTIONS or value not in ("Unknown", "Supported", "Unsupported")
            for key, value in capabilities.items()
        ):
            raise ValueError(f"{role}: invalid capabilities")
        devices.append(Device(role, kind, model, vendor=str(entry.get("vendor", "—")),
                              joint_names=tuple(joints), capabilities=tuple(capabilities.items()),
                              source=str(entry.get("source", ""))))
    return Workcell(profile["id"], tuple(devices), simulated=profile.get("simulated") is True)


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


class MockBackend(Backend):
    interactive = True

    @property
    def mode(self):
        return "MOCK · SIM FIXTURE" if self.profile.simulated else "MOCK"
    step_duration = .65

    def arm_readback(self, role):
        if not self.available(role):
            return super().arm_readback(role)
        active_jog = self.jogging if self.jogging and self.jogging[0] == role else None
        mode = ("cartesian_jog" if active_jog[3] else "joint_jog") if active_jog else "unreported"
        status = "jogging" if active_jog else {"Running": "running", "Paused": "paused"}.get(self.state, "simulated")
        wrench = next((samples[-1][1] for samples in self.force_history.values() if samples), ())
        return ArmReadback(mode, status, "Mock", wrench, "Simulated")

    def __init__(self, profile="mock_flexiv", interval=80):
        super().__init__()
        self.profiles = fixtures()
        self.timer = QTimer(self, interval=interval)
        self.timer.timeout.connect(self.tick)
        self.jogging = None
        self.apply(profile)
        if interval:
            self.timer.start()

    def apply(self, profile):
        if self.state in ("Running", "Paused") or self.owner in ("Manual", "External"):
            self.log("WARNING", "workcell", "Config", "Release control before changing workcell")
            return False
        self.profile = self.profiles[profile]
        self.health = {d.role: "Online" for d in self.profile.devices}
        self.nominal_joints = {
            d.role: [dict(joint2=.57, joint4=1.14, joint6=.46, J2=.53, J3=-.95, J5=.48).get(n, 0.)
                     for n in d.joint_names]
            for d in self.profile.devices if d.kind == "arm"
        }
        self.joints = {role: positions.copy() for role, positions in self.nominal_joints.items()}
        self.tcp = {role: [.45, 0., .65] for role in self.joints}
        self.tool_position = {d.role: 0. for d in self.profile.devices if d.kind == "tool"}
        self.tool_axes = {d.role: (1000., 0.) for d in self.profile.devices if self.supports(d.role, "linear_axis")}
        self.axis_targets = {}
        self.force_history = {d.role: deque(maxlen=150) for d in self.profile.devices if d.kind == "force"}
        self.state, self.owner = "Ready", "Free"
        self.line_running = False
        self.line_pos = self.elapsed = self.scene_time = 0.
        self.line_speed = .25
        self.step = -1
        self.cycles = 0
        self.last_rx = self.last_tick = monotonic()
        self.inventory_changed.emit()
        self.log("INFO", "workcell", "Config", f"Loaded Mock profile {profile}")
        self.changed.emit()
        return True

    def import_profile(self, path):
        profile = read_profile(path)
        if self.state in ("Running", "Paused") or self.owner in ("Manual", "External"):
            return False
        self.profiles[profile.id] = profile
        return self.apply(profile.id)

    def start(self):
        if self.owner not in ("Free", "Task") or self.state not in ("Ready", "Paused") or any(
            health != "Online" for health in self.health.values()
        ) or not self.joints:
            self.log("WARNING", "workcell", "Tasks", "Start rejected by Mock control checks")
            return False
        if self.state == "Ready":
            self.elapsed, self.step = 0., 0
        self.state, self.owner = "Running", "Task"
        self.line_running = True
        self.log("INFO", "workcell", "Tasks", "Mock insertion started")
        self.changed.emit()
        return True

    def pause(self):
        if self.state != "Running":
            return False
        self.state, self.line_running = "Paused", False
        self.log("INFO", "workcell", "Tasks", "Mock insertion paused")
        self.changed.emit()
        return True

    def stop(self):
        self.end_jog()
        self.line_running = False
        self.axis_targets.clear()
        self.state = "Ready" if all(h == "Online" for h in self.health.values()) else "Fault"
        self.owner = "Free"
        self.step = -1
        self.elapsed = 0.
        self.log("INFO", "workcell", "Control", "Mock software stop acknowledged")
        self.changed.emit()
        return True

    def begin_jog(self, role, axis, direction, cartesian=False):
        feature = "cartesian_jog" if cartesian else "joint_jog"
        values = (self.tcp if cartesian else self.joints).get(role, ())
        if (self.state != "Ready" or self.owner != "Free" or not self.available(role)
                or not self.supports(role, feature) or not 0 <= axis < len(values) or direction not in (-1, 1)):
            self.log("WARNING", role, "Control", "Mock jog rejected")
            return False
        self.owner = "Manual"
        self.jogging = (role, axis, direction, cartesian, monotonic())
        self.changed.emit()
        return True

    def end_jog(self):
        self.jogging = None
        if self.owner == "Manual":
            self.owner = "Free"

    def command_tool(self, role, value):
        if (self.owner != "Free" or self.state != "Ready" or not self.available(role)
                or role not in self.tool_position or not 0 <= value <= 1
                or not any(self.supports(role, f) for f in ("electric", "pneumatic", "vacuum"))):
            return False
        self.tool_position[role] = value
        if role in self.tool_axes:
            self.axis_targets[role, 0] = 1000 * (1 - value)
        self.log("INFO", role, "Tool", f"Mock command accepted · {value:.0%}")
        self.changed.emit()
        return True

    def command_axis(self, role, axis, value):
        if not self.available(role) or role not in self.tool_axes:
            return False
        if axis == "stop_rotation":
            self.axis_targets.pop((role, 1), None)
        elif self.state == "Ready" and self.owner == "Free":
            if axis == "line" and 0 <= value <= 1000:
                self.axis_targets[role, 0] = value
            elif axis == "rotation" and -90 <= value <= 270:
                self.axis_targets[role, 1] = value
            else:
                return False
        else:
            return False
        self.log("INFO", role, "Tool", f"Mock {axis}: {value}")
        self.changed.emit()
        return True

    def command_line(self, running, speed):
        if (self.state != "Ready" or self.owner != "Free" or not 0. <= speed <= .5
                or not all(self.available(d.role) for d in self.profile.devices if d.kind in ("conveyor", "plc"))):
            return False
        self.line_running, self.line_speed = running, speed
        self.log("INFO", "conveyor", "Line", "Mock line started" if running else "Mock line stopped")
        self.changed.emit()
        return True

    def inject(self, role, status):
        if role not in self.health or status not in ("Fault", "Offline", "Stale", "Online"):
            return False
        self.health[role] = status
        if status != "Online":
            self.end_jog()
            self.axis_targets.clear()
            self.state, self.owner, self.line_running = "Fault", "Free", False
        elif all(h == "Online" for h in self.health.values()):
            self.state, self.step = "Ready", -1
        self.log("INFO" if status == "Online" else "ERROR", role, "Mock scenario", status)
        self.changed.emit()
        return True

    def conflict(self, enabled):
        if self.state in ("Running", "Paused"):
            return False
        self.end_jog()
        self.owner = "External" if enabled else "Free"
        self.log("WARNING" if enabled else "INFO", "workcell", "Control",
                 "Mock control held by external client" if enabled else "External control released")
        self.changed.emit()
        return True

    def tick(self, dt=None):
        now = monotonic()
        dt = min(now - self.last_tick, .25) if dt is None else dt
        self.last_tick = self.last_rx = now
        self.scene_time += dt
        if self.line_running:
            self.line_pos += self.line_speed * dt
        if self.jogging:
            role, axis, direction, cartesian, started = self.jogging
            if now - started > 3 or not self.available(role):
                self.end_jog()
            else:
                values = (self.tcp if cartesian else self.joints)[role]
                limit = 1.2 if cartesian else pi / 2
                values[axis] = max(-limit, min(limit, values[axis] + dt * direction * (.08 if cartesian else .45)))
        if self.state == "Running":
            self.elapsed += dt
            if self.elapsed >= len(STEPS) * self.step_duration:
                self.step = len(STEPS)
                self.cycles += 1
                self.state, self.owner, self.line_running = "Ready", "Free", False
                self.log("INFO", "workcell", "Tasks", "Mock cycle complete")
            else:
                new_step = int(self.elapsed / self.step_duration)
                if new_step != self.step:
                    self.step = new_step
                    self.log("INFO", "workcell", "Tasks", STEPS[self.step])
                for role, joints in self.joints.items():
                    for axis in range(len(joints)):
                        joints[axis] = self.nominal_joints[role][axis] + .16 * sin(self.elapsed * 1.4 + axis)
                    self.tcp[role] = [.46 + .12 * sin(self.elapsed), .07 * cos(self.elapsed), .69]
        for key, target in list(self.axis_targets.items()):
            role, i = key
            axes = list(self.tool_axes[role])
            step = (550. if i == 0 else 85.) * dt
            axes[i] += max(-step, min(step, target - axes[i]))
            self.tool_axes[role] = tuple(axes)
            if abs(axes[i] - target) < .001:
                del self.axis_targets[key]
        contact = 9. if self.state == "Running" and self.step in (7, 8) else 0.
        for index, (role, history) in enumerate(self.force_history.items()):
            if self.available(role):
                t = self.scene_time
                history.append((t, (.32*sin(t*3), .24*cos(t*4), 1.6 + contact + .3*sin(t*6) + index*.35,
                                    .17*sin(t*2), .10*cos(t*3), .09*sin(t*4))))
        self.changed.emit()


class RosBackend(Backend):
    """Read-only bridge to the deployed ROS WorkcellStatus contract."""
    mode = "ROS · READ ONLY"

    def __init__(self, topic):
        super().__init__()
        self.mailbox = deque(maxlen=1)
        self.stopping = ThreadEvent()
        self.thread = Thread(target=self._spin, args=(topic,), name="workcell-ros", daemon=True)
        self.thread.start()
        self.timer = QTimer(self, interval=150)
        self.timer.timeout.connect(self._receive)
        self.timer.start()

    def _spin(self, topic):
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from rclpy.signals import SignalHandlerOptions
            from anyplug_interfaces.msg import WorkcellStatus

            context = Context()
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("anyplug_control_center", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(WorkcellStatus, topic, self._snapshot, qos)
            try:
                while not self.stopping.is_set() and context.ok():
                    executor.spin_once(timeout_sec=.2)
            finally:
                executor.shutdown()
                node.destroy_node()
                context.try_shutdown()
        except Exception as error:
            self.mailbox.append(str(error))

    def _snapshot(self, message):
        devices = tuple(Device(d.role, d.kind, d.model, driver=d.driver, joint_names=tuple(d.joint_names))
                        for d in message.devices)
        self.mailbox.append((Workcell(message.workcell_id, devices), message.mode, monotonic()))

    def _receive(self):
        try:
            item = self.mailbox.pop()
        except IndexError:
            item = None
        if isinstance(item, str):
            self.log("ERROR", "workcell", "ROS", item)
        elif item is not None:
            profile, mode, self.last_rx = item
            self.mode = f"ROS · {mode.upper()} · READ ONLY"
            self.state = "Receiving"
            if profile != self.profile:
                self.profile = profile
                self.health = {d.role: "Configured" for d in profile.devices}
                self.inventory_changed.emit()
                self.log("INFO", "workcell", "ROS", f"Received {profile.id}")
        if self.last_rx is not None and self.age() > 3 and self.state != "Stale":
            self.state = "Stale"
            self.health = {d.role: "Stale" for d in self.profile.devices}
            self.log("WARNING", "workcell", "ROS", "Workcell status timed out")
        elif item is not None and not isinstance(item, str):
            self.health = {d.role: "Configured" for d in self.profile.devices}
        self.changed.emit()

    def close(self):
        self.timer.stop()
        self.stopping.set()
        self.thread.join(timeout=1)
