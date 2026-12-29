"""Dobot PULSA 7 hardware adapter owned by AnyPlug Control Center."""
from __future__ import annotations

from collections import deque
import json
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from action_msgs.msg import GoalStatus, GoalStatusArray
from std_msgs.msg import String
from anyplug_interfaces.srv import GetPose, MovJ, MovL, ServoP, Stop

from .control_laws import pose_difference, pose_from_vector

FEED_TOPIC = "/dobot_bringup_ros2/msg/FeedInfo"
GET_POSE_SERVICE = "/dobot_bringup_ros2/srv/GetPose"
MOVE_J_SERVICE = "/dobot_bringup_ros2/srv/MovJ"
MOVE_L_SERVICE = "/dobot_bringup_ros2/srv/MovL"
SERVO_P_SERVICE = "/dobot_bringup_ros2/srv/ServoP"
STOP_SERVICE = "/dobot_bringup_ros2/srv/Stop"
CONFLICT_TOPICS = ("/anyplug/waypoint_task/_action/status",)


def parse_move_request(req):
    target = np.asarray(req.target, dtype=float)
    if req.motion not in ("move_l", "move_j_pose", "move_j_joint"):
        raise ValueError("Invalid start motion")
    if target.shape != (6,) or not np.isfinite(target).all():
        raise ValueError("Expected six finite start coordinates")
    if req.user != 0 or req.tool != 0:
        raise ValueError("Start move requires User 0 / Tool 0")
    if not 1 <= req.speed <= 20 or not 1 <= req.acceleration <= 100:
        raise ValueError("Start speed must be 1..20 and acceleration 1..100")
    bounds = (req.max_distance_mm, req.max_rotation_deg, req.max_joint_delta_deg)
    if not np.isfinite(bounds).all():
        raise ValueError("Non-finite start limits")
    if req.motion == "move_j_joint":
        if req.max_joint_delta_deg <= 0 or req.max_distance_mm or req.max_rotation_deg:
            raise ValueError("Joint target requires a positive per-axis range only")
        return target.copy()
    if req.max_distance_mm <= 0 or not 0 < req.max_rotation_deg <= 180 or req.max_joint_delta_deg:
        raise ValueError("Pose target requires positive distance and rotation limits only")
    return pose_from_vector(target)


def build_movj_request(req):
    # MovJ v and a are percentages. Never reuse the MovL linear speed parameter.
    return MovJ.Request(
        mode=req.motion == "move_j_joint",
        **dict(zip("abcdef", map(float, req.target))),
        param_value=["user=0", "tool=0", f"v={req.speed}", f"a={req.acceleration}", "cp=0"],
    )


def build_movl_request(target: np.ndarray, speed: int, acceleration: int, user: int = 0, tool: int = 0):
    xyz = target[:3, 3] * 1000.0
    rpy = Rotation.from_matrix(target[:3, :3]).as_euler("xyz", degrees=True)
    return MovL.Request(
        mode=False,
        a=float(xyz[0]), b=float(xyz[1]), c=float(xyz[2]),
        d=float(rpy[0]), e=float(rpy[1]), f=float(rpy[2]),
        param_value=[f"user={user}", f"tool={tool}", f"speed={speed}", f"a={acceleration}", "cp=0"],
    )


def build_servop_request(target: np.ndarray):
    xyz = target[:3, 3] * 1000.0
    rpy = Rotation.from_matrix(target[:3, :3]).as_euler("xyz", degrees=True)
    return ServoP.Request(
        a=float(xyz[0]), b=float(xyz[1]), c=float(xyz[2]),
        d=float(rpy[0]), e=float(rpy[1]), f=float(rpy[2]),
        param_value=["t=0.04"],
    )


def at_pose(goal: np.ndarray, actual: np.ndarray) -> bool:
    dist, angle = pose_difference(goal, actual)
    return dist <= 0.0005 and angle <= np.deg2rad(0.2)


class FeedbackBuffer:
    """Ring buffer of timestamped flange poses for exposure-time interpolation."""

    def __init__(self, max_age_s: float = 2.0):
        self.max_age_s = float(max_age_s)
        self.samples: deque[tuple[float, np.ndarray, int]] = deque()

    def push(self, stamp_s: float, pose: np.ndarray, mode: int):
        if self.samples and stamp_s <= self.samples[-1][0]:
            return
        self.samples.append((float(stamp_s), pose.copy(), int(mode)))
        while self.samples and stamp_s - self.samples[0][0] > self.max_age_s:
            self.samples.popleft()

    def latest(self) -> tuple[float, np.ndarray, int] | None:
        return self.samples[-1] if self.samples else None

    def stationary(self, now_s: float, window_s: float = 0.25) -> bool:
        if len(self.samples) < 3 or now_s - self.samples[-1][0] > 0.15:
            return False
        recent = [p for t, p, m in self.samples if now_s - t <= window_s and m == 5]
        if len(recent) < 3:
            return False
        pts = np.array([p[:3, 3] for p in recent], dtype=float)
        return float(np.max(np.ptp(pts, axis=0))) <= 0.0004

    def interpolate(self, stamp_s: float) -> np.ndarray | None:
        if not self.samples:
            return None
        if stamp_s < self.samples[0][0] - 0.02 or stamp_s > self.samples[-1][0] + 0.05:
            return None
        if stamp_s <= self.samples[0][0]:
            return self.samples[0][1].copy()
        if stamp_s >= self.samples[-1][0]:
            return self.samples[-1][1].copy()
        prev_t, prev_p, _ = self.samples[0]
        for t, p, _ in self.samples:
            if t >= stamp_s:
                span = t - prev_t
                if span <= 1e-9:
                    return p.copy()
                alpha = float(np.clip((stamp_s - prev_t) / span, 0.0, 1.0))
                out = np.eye(4, dtype=float)
                out[:3, 3] = (1.0 - alpha) * prev_p[:3, 3] + alpha * p[:3, 3]
                slerp = Slerp([0.0, 1.0], Rotation.from_matrix([prev_p[:3, :3], p[:3, :3]]))
                out[:3, :3] = slerp([alpha])[0].as_matrix()
                return out
            prev_t, prev_p = t, p
        return self.samples[-1][1].copy()


class DobotAdapter:
    """Manages Dobot PULSA 7 feedback, Tool 0 check, MovL, ServoP, and Stop."""

    def __init__(self, node):
        self.node = node
        self.buffer = FeedbackBuffer()
        self.frame_source = "unverified"
        self.verified_at: float | None = None
        self.get_pose_future = None
        self.stop_future = None
        self.servo_future = None
        self.ever_commanded = False
        self.conflicting = False

        self.joints_deg = None
        self.movj_client = node.create_client(MovJ, MOVE_J_SERVICE)
        self.movl_client = node.create_client(MovL, MOVE_L_SERVICE)
        self.servop_client = node.create_client(ServoP, SERVO_P_SERVICE)
        self.stop_client = node.create_client(Stop, STOP_SERVICE)
        self.get_pose_client = node.create_client(GetPose, GET_POSE_SERVICE)
        node.create_subscription(String, FEED_TOPIC, self._on_feed, 10)
        for topic in CONFLICT_TOPICS:
            node.create_subscription(GoalStatusArray, topic, self._on_conflict, 5)

    def now_s(self) -> float:
        return float(self.node.get_clock().now().nanoseconds) * 1e-9

    def _on_conflict(self, msg: GoalStatusArray):
        active = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
        self.conflicting = any(s.status in active for s in msg.status_list)

    def _on_feed(self, msg: String):
        try:
            data = json.loads(msg.data)
            vec = data.get("tool_vector_actual")
            mode = int(data.get("robot_mode", -1))
            if vec is None or len(vec) != 6:
                return
            pose = pose_from_vector(vec)
            stamp = self.now_s()
            self.joints_deg = None
            joints = np.asarray(data.get("q_actual", []), dtype=float)
            if joints.shape == (6,) and np.isfinite(joints).all():
                self.joints_deg = joints
            self.buffer.push(stamp, pose, mode)
            if "user_coordinate" in data and "tool_coordinate" in data:
                if int(data["user_coordinate"]) == 0 and int(data["tool_coordinate"]) == 0:
                    self.frame_source = "feed_ids"
                    self.verified_at = stamp
                else:
                    self.frame_source = "wrong_frame"
        except (ValueError, TypeError, KeyError):
            return

    def check_tool_reference(self, refresh: bool = False):
        if self.frame_source == "feed_ids":
            return
        if self.get_pose_future is not None:
            if not self.get_pose_future.done():
                return
            try:
                res = self.get_pose_future.result()
                latest = self.buffer.latest()
                if res.res == 0 and latest is not None:
                    vals = [float(x) for x in res.robot_return.strip("{}[] ").split(",")[:6]]
                    if len(vals) == 6 and pose_difference(pose_from_vector(vals), latest[1])[0] <= 0.002:
                        self.frame_source = "get_pose_verified"
                        self.verified_at = self.now_s()
            except Exception:
                pass
            self.get_pose_future = None
        if (refresh or self.frame_source != "get_pose_verified") and self.get_pose_client.service_is_ready():
            self.get_pose_future = self.get_pose_client.call_async(GetPose.Request(user=0, tool=0))

    def latest_arm(self) -> tuple[np.ndarray, int]:
        latest = self.buffer.latest()
        if latest is None or self.now_s() - latest[0] > 0.15:
            raise ValueError("Arm feedback expired")
        return latest[1], latest[2]

    def send_servop(self, target: np.ndarray):
        if not self.servop_client.service_is_ready():
            raise ValueError("ServoP service unavailable")
        self.ever_commanded = True
        self.servo_future = self.servop_client.call_async(build_servop_request(target))

    def stop(self):
        self.stop_future = None
        if self.stop_client.service_is_ready():
            self.stop_future = self.stop_client.call_async(Stop.Request())

    def stopped(self) -> bool:
        if self.stop_future is None or not self.stop_future.done():
            return False
        if self.stop_future.result().res != 0:
            raise ValueError("Dobot rejected Stop")
        return self.buffer.stationary(self.now_s())


class StartPoseMove:
    """Single dispatch with measured pose or direct joint completion feedback."""

    def __init__(self, adapter: DobotAdapter):
        self.adapter = adapter
        self.moving = False
        self.target = np.eye(4, dtype=float)

    def reset(self, now: float, request):
        self.request = request
        self.target = parse_move_request(request)
        self.joint = request.motion == "move_j_joint"
        self.linear = request.motion == "move_l"
        self.started = float(now)
        self.sent = self.stable = None
        self.moving = False
        self.future = None
        self.adapter.stop_future = None

    def joint_error(self):
        measured = self.adapter.joints_deg
        if measured is None or measured.shape != (6,) or not np.isfinite(measured).all():
            raise ValueError("Missing or invalid q_actual (degrees)")
        return float(np.max(np.abs(self.target - measured)))

    def reached(self, actual):
        return self.joint_error() <= 0.2 if self.joint else at_pose(self.target, actual)

    def check_range(self, actual):
        r = self.request
        if self.joint:
            delta = self.joint_error()
            if delta > r.max_joint_delta_deg:
                raise ValueError(f"Start joint change {delta:.2f} exceeds {r.max_joint_delta_deg:g} deg")
        else:
            dist, angle = pose_difference(self.target, actual)
            if dist * 1000 > r.max_distance_mm or np.rad2deg(angle) > r.max_rotation_deg:
                raise ValueError(f"Start displacement {dist*1000:.1f} mm / {np.rad2deg(angle):.1f} deg "
                                 f"exceeds {r.max_distance_mm:g} mm / {r.max_rotation_deg:g} deg")

    def _idle(self, mode: int) -> bool:
        now = self.adapter.now_s()
        if mode != 5 or not self.adapter.buffer.stationary(now):
            return False
        self.adapter.check_tool_reference(refresh=False)
        if self.adapter.frame_source == "get_pose_verified":
            if self.adapter.verified_at is None or now - self.adapter.verified_at > 5.0:
                self.adapter.check_tool_reference(refresh=True)
                return False
        return self.adapter.frame_source in ("feed_ids", "get_pose_verified")

    def tick(self, now: float) -> str:
        actual, mode = self.adapter.latest_arm()
        if self.adapter.conflicting:
            raise ValueError("Conflicting arm task active")
        if mode not in (5, 7) or not np.isfinite(actual).all():
            raise ValueError("PULSA 7 must be enabled with valid feedback")
        if not self.adapter.stop_client.service_is_ready():
            raise ValueError("Stop service unavailable")

        if self.sent is None:
            client = self.adapter.movl_client if self.linear else self.adapter.movj_client
            if now - self.started > 3.0:
                raise ValueError("Waiting for verified idle feedback / start motion service")
            if not self._idle(mode) or not client.service_is_ready():
                return "checking_start_pose"
            self.check_range(actual)
            self.sent = now
            self.frame_source = self.adapter.frame_source
            if not self.reached(actual):
                r = self.request
                command = (build_movl_request(self.target, r.speed, r.acceleration, r.user, r.tool)
                           if self.linear else build_movj_request(r))
                self.moving = self.adapter.ever_commanded = True
                self.future = client.call_async(command)
                return "moving_to_start"

        if now - self.sent > 60.0:
            raise ValueError("Start move timed out")
        if self.adapter.frame_source != self.frame_source:
            raise ValueError("Tool feedback source changed during start move")
        if self.future is not None:
            if not self.future.done():
                if now - self.sent > 1.0:
                    raise ValueError("Start move acknowledgement timeout")
                return "waiting_for_start_ack"
            resp = self.future.result()
            if resp.res != 0:
                raise ValueError(f"{self.request.motion} rejected: {resp.res}")
            self.future = None

        if not self.reached(actual) or not self._idle(mode):
            self.stable = None
            return "moving_to_start"
        if self.stable is None:
            self.stable = now
        if now - self.stable >= 0.30:
            self.moving = self.adapter.ever_commanded = False
            return "start_ready"
        return "settling_at_start"
