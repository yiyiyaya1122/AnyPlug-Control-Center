"""Dobot PULSA 7 hardware adapter owned by AnyPlug Control Center."""
from __future__ import annotations

from collections import deque
import json
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from action_msgs.msg import GoalStatus, GoalStatusArray
from std_msgs.msg import String
from anyplug_interfaces.srv import GetPose, MovL, ServoP, Stop

from .control_laws import pose_difference, pose_from_vector

FEED_TOPIC = "/dobot_bringup_ros2/msg/FeedInfo"
GET_POSE_SERVICE = "/dobot_bringup_ros2/srv/GetPose"
MOVE_L_SERVICE = "/dobot_bringup_ros2/srv/MovL"
SERVO_P_SERVICE = "/dobot_bringup_ros2/srv/ServoP"
STOP_SERVICE = "/dobot_bringup_ros2/srv/Stop"
CONFLICT_TOPICS = ("/anyplug/waypoint_task/_action/status",)


def parse_move_request(req) -> tuple[np.ndarray, int, int, int, int]:
    pose_vec = np.asarray(req.target_pose, dtype=float)
    if pose_vec.shape != (6,) or not np.isfinite(pose_vec).all():
        raise ValueError("MoveL requires six finite target_pose values")
    user, tool = int(req.user), int(req.tool)
    if user != 0 or tool != 0:
        raise ValueError("MoveL requires User 0 / Tool 0")
    speed, accel = int(req.speed), int(req.acceleration)
    if not 1 <= speed <= 20:
        raise ValueError("MoveL speed must be 1..20 mm/s")
    if not 1 <= accel <= 100:
        raise ValueError("MoveL acceleration must be 1..100")
    return pose_from_vector(pose_vec), speed, accel, user, tool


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
        if self.stop_client.service_is_ready():
            self.stop_future = self.stop_client.call_async(Stop.Request())

    def stopped(self) -> bool:
        if self.stop_future is None or not self.stop_future.done():
            return False
        if self.stop_future.result().res != 0:
            raise ValueError("Dobot rejected Stop")
        return self.buffer.stationary(self.now_s())


class StartPoseMove:
    """Nonblocking one-shot MovL to the XML-configured start pose."""

    def __init__(self, adapter: DobotAdapter):
        self.adapter = adapter
        self.moving = False
        self.target = np.eye(4, dtype=float)
        self.speed = 10
        self.acceleration = 5
        self.user = 0
        self.tool = 0
        self.started = 0.0
        self.sent: float | None = None
        self.stable: float | None = None
        self.arrived: float | None = None
        self.source = np.eye(4, dtype=float)
        self.frame_source = ""
        self.future = None

    def reset(self, now: float, request):
        self.target, self.speed, self.acceleration, self.user, self.tool = parse_move_request(request)
        self.started = float(now)
        self.sent = self.stable = self.arrived = None
        self.moving = False
        self.future = None
        self.adapter.stop_future = None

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

    def tick(self, now: float, has_fresh_target: bool) -> str:
        actual, mode = self.adapter.latest_arm()
        if self.adapter.conflicting:
            raise ValueError("Conflicting arm task active")
        if mode not in (5, 7) or not np.isfinite(actual).all():
            raise ValueError("PULSA 7 must be enabled with valid feedback")
        if not self.adapter.stop_client.service_is_ready():
            raise ValueError("Stop service unavailable")

        if self.arrived is not None:
            if not at_pose(self.target, actual) or mode != 5:
                raise ValueError("Arm left start pose")
            if now - self.arrived > 5.0:
                raise ValueError("At start pose, no stable target observation")
            if has_fresh_target and self._idle(mode):
                return "start_ready"
            return "waiting_for_fresh_socket"

        if self.sent is None:
            if now - self.started > 3.0:
                raise ValueError("Waiting for verified idle feedback / MovL service")
            if not self._idle(mode) or not self.adapter.movl_client.service_is_ready():
                return "checking_start_pose"
            dist, angle = pose_difference(self.target, actual)
            if dist > 0.25 or angle > np.deg2rad(30.0):
                raise ValueError("S1 start outside local move limit (250 mm / 30 deg)")
            self.sent = now
            self.source = actual.copy()
            self.frame_source = self.adapter.frame_source
            if not at_pose(self.target, actual):
                req = build_movl_request(self.target, self.speed, self.acceleration, self.user, self.tool)
                self.moving = self.adapter.ever_commanded = True
                self.future = self.adapter.movl_client.call_async(req)
                return "moving_to_start"

        if now - self.sent > 60.0:
            raise ValueError("Start pose MovL timed out")
        if self.adapter.frame_source != self.frame_source:
            raise ValueError("Tool feedback source changed during MovL")
        if self.future is not None:
            if not self.future.done():
                if now - self.sent > 1.0:
                    raise ValueError("MovL acknowledgement timeout")
                return "waiting_for_movl"
            resp = self.future.result()
            if resp.res != 0:
                raise ValueError(f"MovL rejected: {resp.res}")
            self.future = None

        delta = self.target[:3, 3] - self.source[:3, 3]
        offset = actual[:3, 3] - self.source[:3, 3]
        along = float(np.clip(np.dot(offset, delta) / max(float(np.dot(delta, delta)), 1e-12), 0.0, 1.0))
        if float(np.linalg.norm(offset - along * delta)) > 0.005:
            raise ValueError("Flange left the straight path during MovL")

        if not at_pose(self.target, actual) or not self._idle(mode):
            self.stable = None
            return "moving_to_start"
        if self.stable is None:
            self.stable = now
        if now - self.stable >= 0.30:
            self.moving = self.adapter.ever_commanded = False
            self.arrived = now
        return "settling_at_start"
