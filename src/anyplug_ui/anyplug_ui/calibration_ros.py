"""Read-only camera and arm inputs for a hand–eye calibration session."""
from dataclasses import dataclass
import json
from threading import Condition, Event
from time import monotonic

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .calibration_geometry import dobot_pose, transform
from .legacy import PULSA_POSE_SERVICE, parse_pulsa_pose, pose_values, pulsa_pose


FLEXIV = "flexiv_rizon4"
PULSA = "dobot_pulsa7"
FLEXIV_TOPIC = "/robot/feedback_arm_tcp"
PULSA_TOPIC = "/dobot_bringup_ros2/msg/FeedInfo"
MAX_FEEDBACK_AGE = 0.6
MAX_IMAGE_AGE = 0.6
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
    def __init__(self, arm_model, color_topic, info_topic, rectified):
        super().__init__("anyplug_handeye")
        self.arm_model = arm_model
        self.color_topic = color_topic
        self.info_topic = info_topic
        self.rectified = rectified
        self.ready = Condition()
        self.frame = None
        self.info = None
        self.pose = None
        self.feed = None
        self.pose_type = self.pose_client = None
        self.robot_input_error = ""
        self.create_subscription(Image, color_topic, self._rgb, SENSOR_QOS)
        self.create_subscription(CameraInfo, info_topic, self._camera_info, SENSOR_QOS)
        if arm_model == FLEXIV:
            from flexiv_ros2_interfaces.msg import FlexivTcpState
            self.create_subscription(FlexivTcpState, FLEXIV_TOPIC, self._flexiv, SENSOR_QOS)
        else:
            self.create_subscription(String, PULSA_TOPIC, self._pulsa, SENSOR_QOS)
            try:
                from dobot_msgs_v4.srv import GetPose
            except ImportError:
                self.robot_input_error = "Source install/dobot/local_setup.bash for Dobot GetPose support."
            else:
                self.pose_type = GetPose
                self.pose_client = self.create_client(GetPose, PULSA_POSE_SERVICE[0])

    def _rgb(self, msg):
        with self.ready:
            self.frame = (monotonic(), msg)
            self.ready.notify_all()

    def _camera_info(self, msg):
        with self.ready:
            self.info = msg

    def _flexiv(self, msg):
        data = np.asarray(pose_values(msg.pose), dtype=float)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not np.isfinite(data).all() or not 0.9 < np.linalg.norm(data[3:]) < 1.1:
            return
        if stamp <= 0 or not -0.05 <= age <= MAX_FEEDBACK_AGE:
            return
        candidate = RobotPose(transform(Rotation.from_quat(data[3:]).as_matrix(), data[:3]),
                              monotonic() - max(0, age), FLEXIV_TOPIC, msg.header.frame_id or "world")
        with self.ready:
            self.pose = candidate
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
                return False, f"Waiting for fresh Flexiv TCP feedback on {FLEXIV_TOPIC}"
            return True, f"Flexiv feedback TCP · {pose.frame}"
        if feed is None or now - feed.received > MAX_FEEDBACK_AGE:
            return False, f"Waiting for fresh Pulsa7 feedback on {PULSA_TOPIC}"
        if feed.mode not in (4, 5, 6):
            return False, f"Pulsa7 robot mode {feed.mode}: stop and wait for an idle/teach state"
        if feed.pose is not None:
            return True, "Pulsa7 feedback · User 0 / Tool 0"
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
