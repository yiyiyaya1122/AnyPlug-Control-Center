"""Camera and arm inputs, plus guarded pose motion for hand–eye sampling."""
from dataclasses import dataclass
import json
from threading import Condition, Event
from time import monotonic, sleep

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .calibration_geometry import dobot_pose, transform
from .calibration_sequence import dobot_pose_mm_deg, flexiv_pose_xyzw, pose_error
from .legacy import PULSA_POSE_SERVICE, parse_pulsa_pose, pose_values, pulsa_pose


FLEXIV = "flexiv_rizon4"
PULSA = "dobot_pulsa7"
FLEXIV_TOPIC = "/robot/feedback_arm_flange"
FLEXIV_TCP_TOPIC = "/robot/feedback_arm_tcp"
FLEXIV_MODE_TOPIC = "/robot/status_mode"
FLEXIV_CABINET_TOPIC = "/cabinet/io_stat"
PULSA_TOPIC = "/dobot_bringup_ros2/msg/FeedInfo"
PULSA_MOVE = "/dobot_bringup_ros2/srv/MovL"
PULSA_STOP = "/dobot_bringup_ros2/srv/Stop"
FLEXIV_POSE_SERVICES = ("/arm_control_service/arm_to_pose", "/task_handle_node/arm_to_pose")
FLEXIV_MODE_SERVICES = ("/arm_control_service/arm_switch_model", "/task_handle_node/arm_switch_model")
FLEXIV_STOP_SERVICES = ("/arm/stop_robot", "/stop_robot")
MAX_FEEDBACK_AGE = 0.6
MAX_IMAGE_AGE = 0.6
ARRIVAL_TRANSLATION_M = 0.0015
ARRIVAL_ROTATION_RAD = np.deg2rad(0.6)
SETTLE_SECONDS = 0.45
MOVE_TIMEOUT = 30.0
SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


@dataclass(frozen=True)
class RobotPose:
    matrix: np.ndarray
    received: float
    source: str
    frame: str


@dataclass(frozen=True)
class DobotFeedback:
    mode: int
    received: float
    controller_tick: int
    pose: RobotPose | None


def decode_pulsa_feedback(data, received):
    """The extended layout may omit User/Tool IDs, so it cannot supply a base/tool-0 pose."""
    values = json.loads(data)
    if not isinstance(values, dict):
        raise ValueError("Invalid Pulsa7 feedback payload")
    pose = None
    if values.get("userCoordinate") == values.get("toolCoordinate") == 0:
        cartesian = pulsa_pose(values["tool_vector_actual"])
        if cartesian is None:
            raise ValueError("Invalid Pulsa7 tool vector")
        pose = RobotPose(dobot_pose(cartesian), received, PULSA_TOPIC, "dobot_user0")
    return DobotFeedback(int(values["robot_mode"]), received, int(values["controller_timer"]), pose)


def camera_intrinsics(image, info, rectified):
    if not image.header.frame_id or image.header.frame_id != info.header.frame_id:
        raise ValueError("RGB and CameraInfo optical frame IDs differ")
    if (image.width, image.height) != (info.width, info.height):
        raise ValueError("RGB and CameraInfo resolutions differ")
    if rectified:
        K = np.asarray(info.p, float).reshape(3, 4)[:, :3].copy()
        D = np.zeros(5)
    else:
        if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
            raise ValueError(f"Unsupported CameraInfo distortion model: {info.distortion_model}")
        K = np.asarray(info.k, float).reshape(3, 3)
        D = np.asarray(info.d, float)
    if K[0, 0] <= 0 or K[1, 1] <= 0 or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise ValueError("CameraInfo does not contain valid intrinsics")
    return K, D


class CalibrationROS(Node):
    def __init__(self, arm_model, color_topic, info_topic, rectified, node_name="anyplug_handeye"):
        super().__init__(node_name)
        self.arm_model = arm_model
        self.color_topic = color_topic
        self.info_topic = info_topic
        self.rectified = rectified
        self.ready = Condition()
        self.frame = None
        self.info = None
        self.pose = None
        self.tcp_pose = None
        self.feed = None
        self.pose_type = self.pose_client = None
        self.move_type = self.move_client = None
        self.stop_type = self.stop_client = None
        self.mode_type = self.mode_client = None
        self.flexiv_mode = ""
        self.flexiv_cabinet = None
        self.robot_input_error = ""
        self.motion_error = ""
        self.create_subscription(Image, color_topic, self._rgb, SENSOR_QOS)
        self.create_subscription(CameraInfo, info_topic, self._camera_info, SENSOR_QOS)
        if arm_model == FLEXIV:
            from anyplug_interfaces.msg import FlexivState, FlexivTcpState
            self.create_subscription(PoseStamped, FLEXIV_TOPIC, self._flexiv_flange, SENSOR_QOS)
            self.create_subscription(FlexivTcpState, FLEXIV_TCP_TOPIC, self._flexiv_tcp, SENSOR_QOS)
            self.create_subscription(String, FLEXIV_MODE_TOPIC, self._flexiv_mode, SENSOR_QOS)
            self.create_subscription(FlexivState, FLEXIV_CABINET_TOPIC, self._flexiv_cabinet, SENSOR_QOS)
            self._prepare_flexiv_motion()
        else:
            self.create_subscription(String, PULSA_TOPIC, self._pulsa, SENSOR_QOS)
            try:
                from anyplug_interfaces.srv import GetPose, MovL, Stop
            except ImportError:
                self.robot_input_error = "Rebuild anyplug_interfaces for Dobot GetPose support."
                self.motion_error = "Rebuild anyplug_interfaces for Dobot MovL and Stop support."
            else:
                self.pose_type = GetPose
                self.pose_client = self.create_client(GetPose, PULSA_POSE_SERVICE[0])
                self.move_type = MovL
                self.move_client = self.create_client(MovL, PULSA_MOVE)
                self.stop_type = Stop
                self.stop_client = self.create_client(Stop, PULSA_STOP)

    def _rgb(self, msg):
        with self.ready:
            self.frame = (monotonic(), msg)
            self.ready.notify_all()

    def _camera_info(self, msg):
        with self.ready:
            self.info = msg

    def _pose_from_msg(self, pose, stamp, source, frame):
        data = np.asarray(pose_values(pose), dtype=float)
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not np.isfinite(data).all() or not 0.9 < np.linalg.norm(data[3:]) < 1.1:
            return None
        if stamp <= 0 or not -0.05 <= age <= MAX_FEEDBACK_AGE:
            return None
        return RobotPose(transform(Rotation.from_quat(data[3:]).as_matrix(), data[:3]),
                         monotonic() - max(0, age), source, frame or "world")

    def _flexiv_flange(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        candidate = self._pose_from_msg(msg.pose, stamp, FLEXIV_TOPIC, msg.header.frame_id)
        if candidate is None:
            return
        with self.ready:
            self.pose = candidate
            self.ready.notify_all()

    def _flexiv_tcp(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        candidate = self._pose_from_msg(msg.pose, stamp, FLEXIV_TCP_TOPIC, msg.header.frame_id)
        if candidate is None:
            return
        with self.ready:
            self.tcp_pose = candidate
            self.ready.notify_all()

    def _pulsa(self, msg):
        try:
            candidate = decode_pulsa_feedback(msg.data, monotonic())
        except (KeyError, TypeError, ValueError):
            return
        with self.ready:
            if self.feed is not None and candidate.controller_tick == self.feed.controller_tick:
                return
            self.feed = candidate
            self.ready.notify_all()

    def _flexiv_mode(self, msg):
        with self.ready:
            self.flexiv_mode = (msg.data or "").strip()
            self.ready.notify_all()

    def _flexiv_cabinet(self, msg):
        with self.ready:
            self.flexiv_cabinet = (monotonic(), bool(msg.is_estop), bool(msg.is_enable))
            self.ready.notify_all()

    def _prepare_flexiv_motion(self):
        try:
            from plug_interface.srv import ArmSwitchModel, ArmToPose
            from anyplug_interfaces.srv import StopRobot
        except ImportError:
            self.motion_error = "Load the ROS workspace with Flexiv ArmToPose and StopRobot support."
            return
        pose_path = self._first_service(FLEXIV_POSE_SERVICES, "plug_interface/srv/ArmToPose")
        mode_path = self._first_service(FLEXIV_MODE_SERVICES, "plug_interface/srv/ArmSwitchModel")
        stop_path = self._first_service(FLEXIV_STOP_SERVICES, "anyplug_interfaces/srv/StopRobot")
        if pose_path is None:
            self.motion_error = "Waiting for Flexiv arm_to_pose."
        self.move_type = ArmToPose
        self.move_client = self.create_client(ArmToPose, pose_path or FLEXIV_POSE_SERVICES[0])
        self.mode_type = ArmSwitchModel
        self.mode_client = self.create_client(ArmSwitchModel, mode_path or FLEXIV_MODE_SERVICES[0])
        self.stop_type = StopRobot
        self.stop_client = self.create_client(StopRobot, stop_path or FLEXIV_STOP_SERVICES[0])

    def _first_service(self, paths, type_name):
        available = dict(self.get_service_names_and_types())
        for path in paths:
            if type_name in available.get(path, ()):
                return path
        return None

    def camera(self, after=None):
        def exposure(msg):
            stamp = msg.header.stamp
            return stamp.sec + stamp.nanosec * 1e-9

        def ros_time():
            return self.get_clock().now().nanoseconds * 1e-9

        matched = True
        with self.ready:
            if after is not None:
                exposure_after = ros_time() - (monotonic() - after)
                matched = self.ready.wait_for(
                    lambda: self.frame is not None and self.frame[0] > after
                    and exposure(self.frame[1]) >= exposure_after, timeout=1.5,
                )
            frame, info = self.frame, self.info
        if not matched or frame is None or monotonic() - frame[0] > MAX_IMAGE_AGE:
            raise ValueError(f"Waiting for a fresh image on {self.color_topic}")
        if info is None:
            raise ValueError(f"Waiting for CameraInfo on {self.info_topic}")
        msg = frame[1]
        stamp = exposure(msg)
        if stamp <= 0 or not -0.05 <= ros_time() - stamp <= MAX_IMAGE_AGE:
            raise ValueError(f"Image stamps on {self.color_topic} are stale or use a different clock")
        return msg, *camera_intrinsics(msg, info, self.rectified)

    def robot_status(self):
        with self.ready:
            pose, feed = self.pose, self.feed
        now = monotonic()
        if self.arm_model == FLEXIV:
            if pose is None or now - pose.received > MAX_FEEDBACK_AGE:
                return False, f"Waiting for fresh Flexiv flange feedback on {FLEXIV_TOPIC}"
            return True, f"Flexiv flange · {pose.frame}"
        if feed is None or now - feed.received > MAX_FEEDBACK_AGE:
            return False, f"Waiting for fresh Pulsa7 feedback on {PULSA_TOPIC}"
        if feed.mode not in (4, 5, 6):
            return False, f"Pulsa7 robot mode {feed.mode}: stop and wait for an idle/teach state"
        if feed.pose is not None:
            return True, "Pulsa7 flange · User 0 / Tool 0"
        if self.pose_client is None or not self.pose_client.service_is_ready():
            return False, self.robot_input_error or f"Waiting for {PULSA_POSE_SERVICE[0]}"
        return True, "Pulsa7 GetPose ready · User 0 / Tool 0"

    def robot(self, after=None):
        ok, reason = self.robot_status()
        if not ok:
            raise ValueError(reason)
        with self.ready:
            if self.arm_model == FLEXIV or (self.feed is not None and self.feed.pose is not None):
                def available_pose():
                    return self.pose if self.arm_model == FLEXIV else self.feed.pose

                def is_new():
                    pose = available_pose()
                    return pose is not None and (after is None or pose.received > after)

                if not self.ready.wait_for(is_new, timeout=MAX_FEEDBACK_AGE):
                    raise ValueError("No new arm pose received after the camera frame")
                pose = available_pose()
                if monotonic() - pose.received > MAX_FEEDBACK_AGE:
                    raise ValueError("Arm pose expired during capture")
                if self.arm_model == FLEXIV or self.feed.mode in (4, 5, 6):
                    return pose
                raise ValueError("Pulsa7 started moving during capture")

        future = self.pose_client.call_async(self.pose_type.Request(user=0, tool=0))
        complete = Event()
        future.add_done_callback(lambda _: complete.set())
        if not complete.wait(1.0):
            self.pose_client.remove_pending_request(future)
            raise ValueError("Pulsa7 GetPose(User=0, Tool=0) timed out")
        ok, reason = self.robot_status()
        if not ok:
            raise ValueError(reason)
        with self.ready:
            if self.feed.mode not in (4, 5, 6):
                raise ValueError("Pulsa7 left the idle/teach state during GetPose")
        cartesian = parse_pulsa_pose(future.result())
        if cartesian is None:
            raise ValueError("Pulsa7 GetPose rejected User 0 / Tool 0 or returned an invalid pose")
        return RobotPose(dobot_pose(cartesian), monotonic(), PULSA_POSE_SERVICE[0], "dobot_user0")

    def _call(self, client, request, timeout, missing):
        if client is None or not client.service_is_ready():
            raise ValueError(missing)
        future = client.call_async(request)
        complete = Event()
        future.add_done_callback(lambda _: complete.set())
        if not complete.wait(timeout):
            client.remove_pending_request(future)
            raise ValueError(missing.replace("Waiting for", "Timed out waiting for"))
        return future.result()

    def motion_status(self):
        if self.motion_error and self.move_client is None:
            return False, self.motion_error
        if self.arm_model == FLEXIV:
            ok, reason = self.robot_status()
            if not ok:
                return False, reason
            with self.ready:
                cabinet, mode = self.flexiv_cabinet, self.flexiv_mode
            if cabinet is None or monotonic() - cabinet[0] > 3.5:
                return False, "Waiting for Flexiv cabinet safety feedback"
            if cabinet[1]:
                return False, "Hardware E-stop active. Check the physical safety circuit."
            if not cabinet[2]:
                return False, "Flexiv is disabled. Use Enable robot."
            if mode.lower() in ("estop", "stopped"):
                return False, f"Flexiv is {mode}."
            if self.move_client is None or not self.move_client.service_is_ready():
                pose_path = self._first_service(FLEXIV_POSE_SERVICES, "plug_interface/srv/ArmToPose")
                if pose_path and self.move_type is not None:
                    self.move_client = self.create_client(self.move_type, pose_path)
                if self.move_client is None or not self.move_client.service_is_ready():
                    return False, self.motion_error or "Waiting for Flexiv arm_to_pose."
            with self.ready:
                tcp = self.tcp_pose
            if tcp is None or monotonic() - tcp.received > MAX_FEEDBACK_AGE:
                return False, f"Waiting for fresh Flexiv TCP feedback on {FLEXIV_TCP_TOPIC}"
            return True, "Flexiv ready for pose motion"
        with self.ready:
            feed = self.feed
        if feed is None or monotonic() - feed.received > MAX_FEEDBACK_AGE:
            return False, f"Waiting for fresh Pulsa7 feedback on {PULSA_TOPIC}"
        if feed.mode == 9:
            return False, "Pulsa7 reports an alarm. Resolve its cause, then use Clear alarm."
        if feed.mode == 6:
            return False, "Pulsa7 is in free drag. Stop drag before automatic sampling."
        if feed.mode == 4:
            return False, "Pulsa7 is disabled. Use Enable robot."
        if feed.mode == 11:
            return False, "Pulsa7 reports a collision. Check the arm before continuing."
        if feed.mode not in (5, 7):
            return False, f"Pulsa7 robot mode {feed.mode}: wait for enabled idle"
        if self.move_client is None or not self.move_client.service_is_ready():
            return False, self.motion_error or f"Waiting for {PULSA_MOVE}"
        return True, "Pulsa7 ready for MovL · User 0 / Tool 0"

    def prepare_motion(self):
        ok, reason = self.motion_status()
        if not ok:
            raise ValueError(reason)
        if self.arm_model != FLEXIV:
            return
        with self.ready:
            mode = self.flexiv_mode.lower()
        if mode == "cartesian_tracking":
            return
        if self.mode_client is None:
            raise ValueError("Flexiv pose mode switch is unavailable")
        reply = self._call(self.mode_client, self.mode_type.Request(model="pose"), 15.0,
                           "Waiting for Flexiv arm_switch_model")
        if not reply.success:
            raise ValueError(reply.message or "Could not switch Flexiv to pose mode")

    def stop_motion(self):
        if self.stop_client is None:
            return
        try:
            if self.arm_model == PULSA:
                self._call(self.stop_client, self.stop_type.Request(), 3.0, f"Waiting for {PULSA_STOP}")
            else:
                self._call(self.stop_client, self.stop_type.Request(), 3.0, "Waiting for Flexiv stop_robot")
        except ValueError:
            return

    def current_pose(self):
        if self.arm_model == PULSA:
            with self.ready:
                feed = self.feed
            if feed is not None and feed.pose is not None and monotonic() - feed.pose.received <= MAX_FEEDBACK_AGE:
                return feed.pose
        return self.robot()

    def move_to(self, matrix, speed, interrupted=None):
        self.prepare_motion()
        target = np.asarray(matrix, dtype=float)
        current = self.current_pose()
        translation, angle = pose_error(current.matrix, target)
        if translation <= ARRIVAL_TRANSLATION_M and angle <= ARRIVAL_ROTATION_RAD:
            return
        if self.arm_model == PULSA:
            request = self.move_type.Request()
            request.mode = False
            request.a, request.b, request.c, request.d, request.e, request.f = dobot_pose_mm_deg(target)
            request.param_value = ["user=0", "tool=0", f"v={int(speed)}"]
            reply = self._call(self.move_client, request, 8.0, f"Waiting for {PULSA_MOVE}")
            if getattr(reply, "res", 1) != 0:
                raise ValueError(f"Pulsa7 MovL rejected the planned pose (code {reply.res})")
        else:
            command = self._flexiv_tcp_target(target)
            request = self.move_type.Request()
            x, y, z, qx, qy, qz, qw = flexiv_pose_xyzw(command)
            request.target_pose.position.x = x
            request.target_pose.position.y = y
            request.target_pose.position.z = z
            request.target_pose.orientation.x = qx
            request.target_pose.orientation.y = qy
            request.target_pose.orientation.z = qz
            request.target_pose.orientation.w = qw
            reply = self._call(self.move_client, request, MOVE_TIMEOUT, "Waiting for Flexiv arm_to_pose")
            if not reply.success:
                raise ValueError(reply.message or "Flexiv did not reach the planned pose")
        self._wait_until_arrived(target, interrupted)

    def _flexiv_tcp_target(self, flange_target):
        flange = self.current_pose()
        with self.ready:
            tcp = self.tcp_pose
        if tcp is None or monotonic() - tcp.received > MAX_FEEDBACK_AGE:
            raise ValueError(f"Waiting for fresh Flexiv TCP feedback on {FLEXIV_TCP_TOPIC}")
        mount = np.linalg.inv(flange.matrix) @ tcp.matrix
        return np.asarray(flange_target, dtype=float) @ mount

    def sample_mode(self):
        if self.arm_model == FLEXIV:
            with self.ready:
                return (self.flexiv_mode or "").strip().lower()
        with self.ready:
            feed = self.feed
        return "" if feed is None else str(feed.mode)

    def current_flange(self):
        ok, reason = self.robot_status()
        if not ok:
            raise ValueError(reason)
        with self.ready:
            pose = self.pose if self.arm_model == FLEXIV else (None if self.feed is None else self.feed.pose)
        if pose is not None and monotonic() - pose.received <= MAX_FEEDBACK_AGE:
            return pose
        return self.robot()

    def flange_snapshot(self):
        try:
            pose = self.current_flange()
        except ValueError as error:
            return dict(ok=False, message=str(error), source="", frame="", mode=self.sample_mode(),
                        received_at=0.0, T_base_flange=None)
        return dict(ok=True, message="", source=pose.source, frame=pose.frame, mode=self.sample_mode(),
                    received_at=pose.received, T_base_flange=pose.matrix.tolist())

    def _wait_until_arrived(self, target, interrupted=None):
        deadline = monotonic() + MOVE_TIMEOUT
        while monotonic() < deadline:
            if interrupted is not None and interrupted():
                self.stop_motion()
                raise ValueError("Motion stopped")
            if self.arm_model == PULSA:
                with self.ready:
                    feed = self.feed
                if feed is None or monotonic() - feed.received > MAX_FEEDBACK_AGE:
                    sleep(0.05)
                    continue
                if feed.mode in (9, 11):
                    raise ValueError(f"Pulsa7 robot mode {feed.mode} during motion")
                if feed.mode != 5:
                    sleep(0.05)
                    continue
            try:
                pose = self.current_pose()
            except ValueError:
                sleep(0.05)
                continue
            translation, angle = pose_error(pose.matrix, target)
            if translation <= ARRIVAL_TRANSLATION_M and angle <= ARRIVAL_ROTATION_RAD:
                sleep(SETTLE_SECONDS)
                return
            sleep(0.05)
        self.stop_motion()
        raise ValueError("The arm did not reach the planned pose in time")
