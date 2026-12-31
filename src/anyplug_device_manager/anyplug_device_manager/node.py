"""ROS 2 device manager, with no dependency on the desktop application."""
import fcntl
import json
import os
from pathlib import Path
import signal
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message, get_service
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import String

from anyplug_interfaces.msg import TaskStatus
from anyplug_interfaces.srv import ManageDevice

from .machine_profile import load_machine_profile, parse_machine_profile
from . import aubo_readonly as aubo
from .registry import joint_hold, slot
from .supervisor import Runtime, Supervisor
from .gnome_runner import GnomeTerminalProcess, GnomeTerminalRunner
from .tmux_runner import TmuxProcess, TmuxRunner

STATUS = "/anyplug/device_manager/status"
SERVICE = "/anyplug/device_manager/manage"
TASK = "/task_action_server/_action/status"
TASK_STATE = "/task_status"
ARM_JOINT = "/robot/feedback_arm_joint"
DOBOT_JOINT = "/joint_states_robot"
DOBOT_STATUS = "/dobot_msgs/msg/RobotStatus"
DOBOT_FEED = "/dobot_bringup_ros2/msg/FeedInfo"
DOBOT_DISABLE = "/dobot_bringup_ros2/srv/DisableRobot"
PULSA = "dobot_pulsa7"
DISABLE_TIMEOUT = 4.
TOOL_STATE = "/rgi_gripper_rot_driver/end_tool_dahuan_state_all"


def pulsa_disable_required(model, operation, mode):
    """Stop and workcell shutdown disable an enabled Pulsa7. Restart leaves enable unchanged."""
    return model == PULSA and operation in ("stop", "stop_disconnected", "shutdown") and mode != 4


def rgb_topics(role):
    return [f"/{role}/{suffix}" for suffix in (
        "color/image_rect_raw", "color/image_raw", "color/color_raw",
        "color/image_rect_raw/compressed", "color/image_raw/compressed", "color/color_raw/compressed",
    )]


def valid_image(message):
    if isinstance(message, CompressedImage):
        return len(message.data) > 4 and bytes(message.data[:2]) == b"\xff\xd8"
    channels = {"rgb8": 3, "bgr8": 3, "mono8": 1, "8uc1": 1, "rgba8": 4, "bgra8": 4}
    count = channels.get(message.encoding.lower(), 0)
    return bool(count and message.width and message.height and message.step >= message.width * count
                and len(message.data) >= message.height * message.step)


class ManagerNode(Node):
    def __init__(self, **kwargs):
        super().__init__("anyplug_device_manager", **kwargs)
        base = Path.home() / ".config/anyplug-control"
        root = Path(self.declare_parameter("state_dir", str(base)).value).expanduser()
        root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.lock = (root / "manager.lock").open("a")
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            self.lock.close()
            raise ValueError(f"A manager already owns {root}") from error
        self.session_token = os.environ.get("ANYPLUG_TMUX_TOKEN", "")
        if self.session_token and os.environ.get("TMUX"):
            runner = TmuxRunner(os.environ["ANYPLUG_TMUX_SESSION"], os.environ.get("ANYPLUG_TMUX_ENV"))
        elif self.session_token and os.environ.get("ANYPLUG_GNOME_RUN_DIR"):
            runner = GnomeTerminalRunner(
                os.environ["ANYPLUG_GNOME_RUN_DIR"],
                os.environ.get("ANYPLUG_GNOME_ENV"),
                os.environ.get("ANYPLUG_GNOME_WORKSPACE"),
            )
        else:
            runner = None
        self.supervisor = Supervisor(root / "devices.json", root / "logs", process_runner=runner)
        self.shutting_down = False
        self.autostart_at = None
        machine_yaml = str(self.declare_parameter("machine_yaml", "").value).strip()
        auto_start_value = self.declare_parameter("auto_start", True).value
        auto_start = auto_start_value if isinstance(auto_start_value, bool) else str(auto_start_value).lower() == "true"
        if machine_yaml:
            self.apply_machine_yaml(machine_yaml, auto_start)
        self.feedback = {}
        self.aubo_sample = None
        self.create_subscription(String, aubo.TOPIC, self.aubo_state, 1)
        self.stationary = {}
        self.arm_previous = None
        self.dobot_status_at = None
        self.dobot_mode = None
        self.disable_type = None
        self.disable_client = None
        self.pulsa_disable_pending = None
        self.sources = {}
        self.external = {}
        self.task_idle = None
        self.server_task_idle = None
        self.control_worker = Runtime()
        self.tool_control_worker = Runtime()
        self.graph_due = 0.
        self.status = self.create_publisher(String, STATUS, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(ManageDevice, SERVICE, self.manage)
        self.create_subscription(GoalStatusArray, TASK, self.task_feedback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TaskStatus, TASK_STATE, self.server_task_feedback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.watch_type("anyplug_interfaces/msg/FlexivJointState", ARM_JOINT, self.flexiv_joints)
        self.watch_type("anyplug_interfaces/msg/RobotStatus", DOBOT_STATUS, self.dobot_status,
                        "source install/dobot before starting the control center")
        self.create_subscription(String, DOBOT_FEED, self.dobot_feed, qos_profile_sensor_data)
        self.watch_disable_service()
        self.create_subscription(JointState, DOBOT_JOINT, self.dobot_joints, qos_profile_sensor_data)
        self.watch_type("anyplug_interfaces/msg/RgiState", TOOL_STATE, self.tool_feedback)
        self.create_timer(.25, self.poll)

    def apply_machine_yaml(self, path, auto_start):
        profiles, domain, skipped = load_machine_profile(path)
        self.supervisor.replace(profiles)
        names = ", ".join(sorted(profiles))
        self.get_logger().info(f"Loaded {len(profiles)} devices from {path}: {names}")
        if skipped:
            self.get_logger().info(f"Skipped disabled devices: {', '.join(skipped)}")
        if domain is not None and str(domain) != os.environ.get("ROS_DOMAIN_ID", "0"):
            self.get_logger().warning(
                f"Machine YAML ROS domain is {domain}; current ROS_DOMAIN_ID is "
                f"{os.environ.get('ROS_DOMAIN_ID', '0')}")
        if auto_start:
            self.autostart_at = monotonic() + 1.5
            self.get_logger().info("Configured drivers will start after ROS discovery")

    def watch_type(self, name, topic, callback, hint="source the legacy overlay for hardware status"):
        try:
            cls = get_message(name)
        except (ImportError, AttributeError):
            self.get_logger().warning(f"{name} unavailable: {hint}")
            return
        self.create_subscription(cls, topic, callback, qos_profile_sensor_data)

    def arm_model(self):
        runtime = self.supervisor.runtimes.get("arm_main")
        profile = runtime.active if runtime is not None and runtime.active else self.supervisor.profiles.get("arm_main")
        return profile["model"] if profile else ""

    def note_arm(self, message, count, label):
        valid, still, self.arm_previous = joint_hold(message.position, message.velocity, count, self.arm_previous)
        now = monotonic()
        self.feedback["arm_main"] = (now, valid, f"Received {count} {label} joint positions" if valid else "Invalid joint feedback")
        self.stationary["arm_main"] = (now, still)

    def aubo_state(self, message):
        active = self.supervisor.runtimes["arm_main"].active
        if not active or active["model"] != aubo.MODEL:
            return
        try:
            data = aubo.validate_sample(json.loads(message.data), active["configuration"]["address"])
        except (ValueError, TypeError, OverflowError):
            return
        now = monotonic()
        valid, still, self.arm_previous = joint_hold(data["position"], data["velocity"], 6, self.arm_previous)
        self.stationary["arm_main"] = (now, still)
        self.aubo_sample = data
        detail = f"ROS2 · {data['address']} · {data['mode']} · {data['safety']}"
        self.feedback["arm_main"] = (now, valid, detail)

    def flexiv_joints(self, message):
        if self.arm_model() not in ("dobot_pulsa7", aubo.MODEL):
            self.note_arm(message, 7, "Flexiv")

    def dobot_status(self, _message):
        self.dobot_status_at = monotonic()

    def dobot_feed(self, message):
        try:
            self.dobot_mode = int(json.loads(message.data)["robot_mode"])
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    def watch_disable_service(self):
        try:
            self.disable_type = get_service("anyplug_interfaces/srv/DisableRobot")
        except (ImportError, AttributeError, ValueError):
            self.get_logger().warning(
                "anyplug_interfaces/srv/DisableRobot unavailable: source install/dobot before starting the control center")
            return
        self.disable_client = self.create_client(self.disable_type, DOBOT_DISABLE)

    def pulsa_should_disable(self, operation):
        return pulsa_disable_required(self.arm_model(), operation, self.dobot_mode)

    def start_pulsa_disable(self):
        if self.disable_client is None or self.disable_type is None or not self.disable_client.service_is_ready():
            self.get_logger().warning("Pulsa7 DisableRobot unavailable; stopping the driver without disabling")
            return None
        return self.disable_client.call_async(self.disable_type.Request())

    def queue_pulsa_disable(self, kind, role="arm_main", allowed=True, disconnected=False):
        if self.pulsa_disable_pending:
            raise ValueError("Pulsa7 disable is already in progress")
        if kind != "shutdown" and not disconnected and not allowed:
            raise ValueError("Stop blocked: confirm task idle and fresh stationary device feedback")
        if not self.pulsa_should_disable("shutdown" if kind == "shutdown" else
                                         "stop_disconnected" if disconnected else "stop"):
            return None
        future = self.start_pulsa_disable()
        if future is None:
            return None
        self.pulsa_disable_pending = {
            "kind": kind, "role": role, "disconnected": disconnected,
            "future": future, "deadline": monotonic() + DISABLE_TIMEOUT,
        }
        return "Disabling Pulsa7 before stopping the driver"

    def pulsa_disable_note(self, future, timed_out):
        if timed_out:
            return "Pulsa7 disable timed out"
        try:
            reply = future.result()
        except Exception as error:
            return f"Pulsa7 disable failed: {error}"
        if getattr(reply, "res", None) == 0:
            return "Pulsa7 disabled"
        return f"Pulsa7 disable rejected (code {getattr(reply, 'res', 'unknown')})"

    def finish_pulsa_disable(self):
        pending = self.pulsa_disable_pending
        if not pending:
            return
        future = pending["future"]
        timed_out = monotonic() >= pending["deadline"]
        if not future.done() and not timed_out:
            return
        if not future.done():
            self.disable_client.remove_pending_request(future)
        note = self.pulsa_disable_note(future, timed_out and not future.done())
        if note != "Pulsa7 disabled":
            self.get_logger().warning(f"{note}; stopping the driver anyway")
        self.pulsa_disable_pending = None
        try:
            if pending["kind"] == "shutdown":
                self.stop_after_pulsa_disable()
            elif pending["disconnected"]:
                self.supervisor.stop(pending["role"])
            else:
                self.supervisor.stop(pending["role"], allowed=True)
        except ValueError as error:
            self.get_logger().error(str(error))

    def dobot_joints(self, message):
        if self.arm_model() != "dobot_pulsa7":
            return
        if self.dobot_status_at is None or monotonic() - self.dobot_status_at >= 1.5:
            return
        # The driver publishes joint positions only from validated live feedback.
        # Port 29999 readiness is a separate condition for manual commands.
        self.note_arm(message, 6, "Pulsa7")

    def tool_feedback(self, message):
        now = monotonic()
        ready = bool(message.ready and not message.alarm)
        self.feedback["tool_main"] = (now, ready, f"RGI position {message.pos}, angle {message.rot_deg}°"
                                      if ready else f"RGI not ready, alarm {message.alarm}")
        self.stationary["tool_main"] = (now, ready and not message.busy)

    def task_feedback(self, message):
        self.task_idle = all(goal.status in (4, 5, 6) for goal in message.status_list)

    def server_task_feedback(self, message):
        self.server_task_idle = message.task_status in (0, 2, 3)

    @staticmethod
    def stop_signal(state):
        process = getattr(state, "process", state)
        return signal.SIGTERM if isinstance(process, (TmuxProcess, GnomeTerminalProcess)) else signal.SIGINT

    def may_stop(self, role):
        if slot(role)[0] == "camera":
            return True
        item = self.stationary.get(role)
        return bool(self.tasks_idle() and item and monotonic() - item[0] < 1.5 and item[1])

    def tasks_idle(self):
        if self.count_publishers(TASK_STATE):
            return self.server_task_idle is True
        return self.task_idle is True if self.count_publishers(TASK) else True

    def inspect_graph(self):
        graph = dict(self.get_topic_names_and_types())
        for role in self.supervisor.runtimes:
            kind, _ = slot(role)
            if kind == "arm":
                topic = {PULSA: DOBOT_JOINT, aubo.MODEL: aubo.TOPIC}.get(self.arm_model(), ARM_JOINT)
                self.external[role] = bool(self.count_publishers(topic))
                continue
            if kind == "tool":
                self.external[role] = bool(self.count_publishers(TOOL_STATE))
                continue
            available = [topic for topic in rgb_topics(role)
                         if topic in graph and self.count_publishers(topic)]
            self.external[role] = bool(available)
            topic = available[0] if available else None
            previous = self.sources.get(role)
            if previous and previous[0] != topic:
                self.destroy_subscription(previous[1])
                del self.sources[role]
            if topic and role not in self.sources:
                cls = Image if "sensor_msgs/msg/Image" in graph[topic] else CompressedImage
                def frame(message, device=role):
                    valid = valid_image(message)
                    size = f" ({message.width}×{message.height})" if isinstance(message, Image) else ""
                    self.feedback[device] = (monotonic(), valid, f"RGB feedback available{size}" if valid else "Invalid RGB frame")
                qos = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
                self.sources[role] = (topic, self.create_subscription(cls, topic, frame, qos))

    def poll(self):
        self.finish_pulsa_disable()
        if monotonic() >= self.graph_due:
            self.inspect_graph()
            self.graph_due = monotonic() + 1.
        if self.autostart_at is not None and monotonic() >= self.autostart_at:
            self.autostart_at = None
            self.inspect_graph()
            for role, accepted, message in self.supervisor.autostart(self.external):
                text = f"Autostart {role}: {message}"
                if accepted:
                    self.get_logger().info(text)
                else:
                    self.get_logger().error(text)
        for role in self.supervisor.runtimes:
            self.supervisor.monitor(role, self.external.get(role, False), self.feedback.get(role))
        if self.control_worker.process and self.control_worker.process.poll() is not None:
            code = self.control_worker.process.returncode
            self.control_worker.process = None
            self.control_worker.detail = f"Legacy control services exited with code {code}"
        if self.tool_control_worker.process and self.tool_control_worker.process.poll() is not None:
            code = self.tool_control_worker.process.returncode
            self.tool_control_worker.process = None
            self.tool_control_worker.detail = f"End Effector control services exited with code {code}"
        payload = self.supervisor.snapshot()
        arm = self.supervisor.runtimes["arm_main"]
        if arm.state == "Ready" and self.arm_model() == aubo.MODEL and self.aubo_sample:
            payload["aubo"] = self.aubo_sample
        for device in payload["devices"]:
            role = device["id"]
            device["stop_requires_confirmation"] = self.supervisor.disconnected_arm(role, self.feedback.get(role))
        payload["control"] = {"running": self.control_worker.process is not None, "message": self.control_worker.detail}
        payload["tool_control"] = {
            "running": self.tool_control_worker.process is not None,
            "message": self.tool_control_worker.detail,
        }
        self.status.publish(String(data=json.dumps(payload)))

    def start_control(self, role):
        existing = dict(self.get_service_names_and_types())
        if role == "tool_main":
            return self.start_tool_control(existing)
        if not role:
            messages = []
            if self.supervisor.runtimes["tool_main"].state == "Ready":
                messages.append(self.start_tool_control(existing))
            if self.supervisor.runtimes["arm_main"].state == "Ready":
                messages.append(self.start_arm_control(existing))
            if not messages:
                raise ValueError("Start a managed robot or End Effector and wait for feedback")
            return " ".join(messages)
        return self.start_arm_control(existing)

    def start_arm_control(self, existing):
        if self.arm_model() == aubo.MODEL:
            if self.supervisor.runtimes["arm_main"].state != "Ready":
                raise ValueError("Start the AUBO driver and wait for feedback")
            return "AUBO ROS2 command services and motion Action are provided by aubo_driver"
        if any(name.endswith("/arm_to_joint") for name in existing):
            return "Existing legacy control services detected"
        if self.control_worker.process:
            return "Legacy control services are starting"
        if self.supervisor.runtimes["arm_main"].state != "Ready":
            raise ValueError("Start a managed robot and wait for feedback")
        if not self.tasks_idle():
            raise ValueError("Wait for the current task to finish before starting control services")
        self.control_worker.process, self.control_worker.log = self.supervisor.spawn(
            "control", ("ros2", "launch", "task_handle", "key_rgi_2.launch.py"))
        self.control_worker.detail = "Legacy controls started; awaiting service discovery"
        return self.control_worker.detail

    def start_tool_control(self, existing):
        if any(name.endswith("/tool_dahunn_ctrl") for name in existing):
            return "Existing End Effector control services detected"
        if self.tool_control_worker.process:
            return "End Effector control services are starting"
        if self.supervisor.runtimes["tool_main"].state != "Ready":
            raise ValueError("Start a managed End Effector and wait for feedback")
        if not self.tasks_idle():
            raise ValueError("Wait for the current task to finish before starting control services")
        self.tool_control_worker.process, self.tool_control_worker.log = self.supervisor.spawn(
            "tool_control", ("ros2", "launch", "end_tool_control", "end_tool_control.launch.py"))
        self.tool_control_worker.detail = "End Effector control started; awaiting service discovery"
        return self.tool_control_worker.detail

    def stop_after_pulsa_disable(self):
        for role, state in self.supervisor.runtimes.items():
            if state.state == "Stopping" and state.next_action == "restart":
                state.next_action, state.next_profile = "stopped", None
            elif state.state == "Restarting":
                state.state, state.detail = "Stopped", "Restart canceled by workcell shutdown"
            elif state.process and state.state != "Stopping":
                self.supervisor.stop(role)
        if self.control_worker.process:
            self.supervisor.send(self.control_worker, self.stop_signal(self.control_worker))
        if self.tool_control_worker.process:
            self.supervisor.send(self.tool_control_worker, self.stop_signal(self.tool_control_worker))

    def shutdown_workcell(self):
        if self.pulsa_disable_pending:
            return "stopping"
        if not self.shutting_down:
            if not self.tasks_idle():
                raise ValueError("Stop blocked: cancel the task and wait for its idle status")
            blocked = [role for role, state in self.supervisor.runtimes.items()
                       if state.process and state.state != "Stopping" and not self.may_stop(role)]
            if blocked:
                raise ValueError(f"Stop blocked: confirm stationary device feedback for {', '.join(blocked)}")
            self.shutting_down = True
            self.autostart_at = None
            deferred = self.queue_pulsa_disable("shutdown")
            if deferred:
                return "stopping"
            self.stop_after_pulsa_disable()
        if (self.control_worker.process or self.tool_control_worker.process
                or any(state.process for state in self.supervisor.runtimes.values())):
            return "stopping"
        return "stopped"

    def manage(self, request, response):
        role, operation = request.device_id, request.operation
        try:
            if operation in ("session_status", "shutdown"):
                if not self.session_token or request.model != self.session_token:
                    raise ValueError("The Device Manager belongs to a different startup session")
                message = (self.shutdown_workcell() if operation == "shutdown" else
                           "stopping" if self.shutting_down else "ready")
            elif getattr(self, "shutting_down", False) and operation in ("start", "restart", "control"):
                raise ValueError("Workcell shutdown is in progress")
            elif getattr(self, "pulsa_disable_pending", None) and operation in ("start", "restart", "stop", "stop_disconnected"):
                raise ValueError("Pulsa7 disable is already in progress")
            elif operation == "control":
                if role != "tool_main" and self.arm_model() == "dobot_pulsa7":
                    if self.supervisor.runtimes["arm_main"].state not in ("Ready", "External"):
                        raise ValueError("Start the Pulsa7 driver and wait for feedback")
                    message = "PULSA 7 commands use the Dobot driver."
                else:
                    message = self.start_control(role)
            elif operation == "import":
                if len(request.configuration_json.encode()) > 60_000:
                    raise ValueError("Machine YAML exceeds 60 kB")
                profiles, domain, skipped = parse_machine_profile(request.configuration_json)
                self.supervisor.store(profiles)
                message = f"Saved {len(profiles)} device configurations. Running drivers were left as-is."
                if skipped:
                    message += f" Disabled: {', '.join(skipped)}."
                if domain is not None and str(domain) != os.environ.get("ROS_DOMAIN_ID", "0"):
                    message += f" File ROS domain is {domain}; the current ROS domain was left unchanged."
            else:
                if role not in self.supervisor.runtimes:
                    raise ValueError("Unknown device slot")
                if operation == "save":
                    if len(request.configuration_json) > 4096:
                        raise ValueError("Configuration is too large")
                    message = self.supervisor.save(role, request.model, json.loads(request.configuration_json))
                elif operation == "start":
                    self.inspect_graph()
                    message = self.supervisor.start(role, self.external.get(role, False))
                elif operation in ("stop", "restart"):
                    if operation == "stop" and role == "arm_main":
                        deferred = self.queue_pulsa_disable("stop", role, allowed=self.may_stop(role))
                        if deferred:
                            message = deferred
                        else:
                            message = self.supervisor.stop(role, allowed=self.may_stop(role))
                    else:
                        message = self.supervisor.stop(role, restart=operation == "restart", allowed=self.may_stop(role))
                elif operation == "stop_disconnected":
                    if not self.supervisor.disconnected_arm(role, self.feedback.get(role)):
                        raise ValueError("The managed arm is no longer in a disconnected fault. Check its current state.")
                    if not self.tasks_idle():
                        raise ValueError("Stop blocked: cancel the task and wait for its idle status.")
                    deferred = self.queue_pulsa_disable("stop", role, disconnected=True) if role == "arm_main" else None
                    message = deferred or self.supervisor.stop(role)
                elif operation == "log":
                    message = self.supervisor.log_tail(role) or "No output in driver log yet"
                else:
                    raise ValueError("Unknown operation")
            response.accepted, response.message = True, message
        except (ValueError, KeyError, OSError, LookupError, TypeError) as error:
            response.accepted, response.message = False, str(error)
        return response

    def shutdown_drivers(self):
        for role, state in self.supervisor.runtimes.items():
            if state.process and self.may_stop(role):
                self.supervisor.send(state, self.stop_signal(state))
            elif state.process:
                self.get_logger().warning(f"Leaving {role} running: stationary feedback not available")
        if self.control_worker.process:
            self.supervisor.send(self.control_worker, self.stop_signal(self.control_worker))
        if self.tool_control_worker.process:
            self.supervisor.send(self.tool_control_worker, self.stop_signal(self.tool_control_worker))
        self.lock.close()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    manager = None
    try:
        manager = ManagerNode()
        rclpy.spin(manager)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        print(f"Device manager could not start: {error}")
        return 2
    finally:
        if manager:
            manager.shutdown_drivers()
            manager.destroy_node()
        rclpy.try_shutdown()
    return 0
