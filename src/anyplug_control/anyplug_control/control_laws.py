"""ROS-free motion control laws owned by AnyPlug Control Center."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, fields
import numpy as np
from scipy.spatial.transform import Rotation

from .calibration_store import rigid

STOP_AT = ("follow", "preapproach", "near_hole", "pin_entry", "insert")
HOLD_STAGES = ("following_hold", "preapproach_hold", "aligned_hold", "inserted_following")


def pose_from_vector(vec_mm_deg) -> np.ndarray:
    v = np.asarray(vec_mm_deg, dtype=float)
    if v.shape != (6,) or not np.isfinite(v).all():
        raise ValueError("Pose vector must contain 6 finite values: X,Y,Z(mm), Rx,Ry,Rz(deg)")
    T = np.eye(4, dtype=float)
    T[:3, 3] = v[:3] / 1000.0
    T[:3, :3] = Rotation.from_euler("xyz", v[3:], degrees=True).as_matrix()
    return T


def pose_difference(goal: np.ndarray, actual: np.ndarray) -> tuple[float, float]:
    dist = float(np.linalg.norm(goal[:3, 3] - actual[:3, 3]))
    angle = float(Rotation.from_matrix(goal[:3, :3].T @ actual[:3, :3]).magnitude())
    return dist, angle


@dataclass(frozen=True)
class YFollowerConfig:
    kp_s: float = 2.5
    ff_gain: float = 1.0
    max_speed_m_s: float = 0.04
    max_accel_m_s2: float = 0.12
    stop_decel_m_s2: float = 0.15
    max_obs_age_s: float = 0.35
    max_prediction_s: float = 0.20
    max_lead_m: float = 0.030
    pos_deadband_m: float = 0.0
    velocity_deadband_m_s: float = 0.002
    velocity_lpf_alpha: float = 0.55
    y_min_m: float = -0.06
    y_max_m: float = 0.06

    def validate(self):
        if self.kp_s < 0 or self.ff_gain < 0:
            raise ValueError("Controller gains must be nonnegative")
        if min(self.max_speed_m_s, self.max_accel_m_s2, self.stop_decel_m_s2) <= 0:
            raise ValueError("Speed and acceleration limits must be positive")
        if self.max_obs_age_s <= 0 or self.max_prediction_s < 0 or self.max_lead_m <= 0:
            raise ValueError("Timing and lead limits must be valid")
        if not (0.0 < self.velocity_lpf_alpha <= 1.0) or self.y_min_m >= self.y_max_m:
            raise ValueError("Invalid LPF alpha or Y soft limits")


@dataclass
class YFollowerOutput:
    mode: str
    reason: str
    y_cmd_m: float
    v_cmd_m_s: float
    v_ff_m_s: float
    v_fb_m_s: float
    y_target_m: float | None
    y_error_m: float | None
    obs_age_s: float | None
    clamped_limit: bool


class SingleAxisYFollower:
    """Single-axis Y follower with velocity feedforward, P feedback, and smooth stop."""

    def __init__(self, start_y_m: float, y_offset_m: float, config: YFollowerConfig):
        config.validate()
        self.config = config
        self.y_offset_m = float(y_offset_m)
        self.y_cmd_m = float(start_y_m)
        self.v_cmd_m_s = 0.0
        self.filtered_vel_m_s = 0.0
        self.last_obs_time_s: float | None = None
        self.last_obs_y_m: float | None = None
        self.last_obs_vy_m_s: float = 0.0
        self.target_lost = False
        self.mode = "holding"

    def update_observation(self, stamp_s: float, socket_y_m: float, socket_vy_m_s: float | None):
        stamp_s, socket_y_m = float(stamp_s), float(socket_y_m)
        if not np.isfinite(stamp_s) or not np.isfinite(socket_y_m):
            return
        if self.last_obs_time_s is not None and stamp_s <= self.last_obs_time_s:
            return
        self.last_obs_time_s = stamp_s
        self.last_obs_y_m = socket_y_m
        self.target_lost = False
        if socket_vy_m_s is not None and np.isfinite(socket_vy_m_s):
            alpha = self.config.velocity_lpf_alpha
            self.filtered_vel_m_s = alpha * float(socket_vy_m_s) + (1.0 - alpha) * self.filtered_vel_m_s
            self.last_obs_vy_m_s = 0.0 if abs(self.filtered_vel_m_s) < self.config.velocity_deadband_m_s else self.filtered_vel_m_s
        else:
            self.last_obs_vy_m_s = 0.0

    def _decelerate(self, dt_s: float, reason: str, obs_age_s: float | None) -> YFollowerOutput:
        cfg = self.config
        dv = cfg.stop_decel_m_s2 * dt_s
        if abs(self.v_cmd_m_s) <= dv:
            self.v_cmd_m_s = 0.0
            self.mode = "holding"
        else:
            self.v_cmd_m_s -= float(np.sign(self.v_cmd_m_s)) * dv
            self.mode = "decelerating"
        next_y = self.y_cmd_m + self.v_cmd_m_s * dt_s
        clamped_y = float(np.clip(next_y, cfg.y_min_m, cfg.y_max_m))
        clamped = clamped_y != next_y
        if clamped:
            self.v_cmd_m_s = 0.0
            self.mode = "holding"
        self.y_cmd_m = clamped_y
        return YFollowerOutput(self.mode, reason, self.y_cmd_m, self.v_cmd_m_s, 0.0, 0.0, None, None, obs_age_s, clamped)

    def step(self, now_s: float, dt_s: float, actual_y_m: float) -> YFollowerOutput:
        cfg = self.config
        if self.target_lost or self.last_obs_time_s is None or self.last_obs_y_m is None:
            return self._decelerate(dt_s, "no_observation", None)
        age = float(now_s) - self.last_obs_time_s
        if age < -0.01 or age > cfg.max_obs_age_s:
            return self._decelerate(dt_s, "stale_observation", age)
        pred_dt = float(np.clip(age, 0.0, cfg.max_prediction_s))
        y_target = self.last_obs_y_m + self.last_obs_vy_m_s * pred_dt + self.y_offset_m
        y_error = y_target - float(actual_y_m)
        err_eff = 0.0 if abs(y_error) <= cfg.pos_deadband_m else y_error
        v_ff = cfg.ff_gain * self.last_obs_vy_m_s
        v_fb = cfg.kp_s * err_eff
        v_des = float(np.clip(v_ff + v_fb, -cfg.max_speed_m_s, cfg.max_speed_m_s))
        max_dv = cfg.max_accel_m_s2 * dt_s
        self.v_cmd_m_s += float(np.clip(v_des - self.v_cmd_m_s, -max_dv, max_dv))
        next_y = self.y_cmd_m + self.v_cmd_m_s * dt_s
        next_y = float(np.clip(next_y, actual_y_m - cfg.max_lead_m, actual_y_m + cfg.max_lead_m))
        clamped_y = float(np.clip(next_y, cfg.y_min_m, cfg.y_max_m))
        clamped = clamped_y != next_y
        if clamped:
            self.v_cmd_m_s = 0.0
        self.y_cmd_m = clamped_y
        self.mode = "following"
        return YFollowerOutput(self.mode, "ok", self.y_cmd_m, self.v_cmd_m_s, v_ff, v_fb, y_target, y_error, age, clamped)


class AxisVelocityEstimator:
    """Sliding-window linear regression for base-frame socket velocity."""

    def __init__(self, window_s: float = 0.30, min_samples: int = 3):
        self.window_s = float(window_s)
        self.min_samples = int(min_samples)
        self.samples: deque[tuple[float, np.ndarray]] = deque()

    def reset(self):
        self.samples.clear()

    def update(self, stamp_s: float, position_base: np.ndarray):
        pos = np.asarray(position_base, dtype=float)
        if not np.isfinite(stamp_s) or pos.shape != (3,) or not np.isfinite(pos).all():
            return
        if self.samples and stamp_s <= self.samples[-1][0] + 1e-9:
            return
        self.samples.append((float(stamp_s), pos.copy()))
        while self.samples and stamp_s - self.samples[0][0] > self.window_s:
            self.samples.popleft()

    def velocity(self) -> np.ndarray | None:
        if len(self.samples) < self.min_samples:
            return None
        times = np.array([s[0] for s in self.samples], dtype=float)
        if times[-1] - times[0] < 0.04:
            return None
        t = times - times[-1]
        vals = np.array([s[1] for s in self.samples], dtype=float)
        denom = float(np.dot(t - t.mean(), t - t.mean()))
        if denom <= 1e-12:
            return None
        return ((t - t.mean()) @ (vals - vals.mean(axis=0))) / denom


class StationaryGate:
    """Visual stationary veto before S2 shallow contact."""

    def __init__(self, window_s: float = 0.35, min_samples: int = 6,
                 max_span_m: float = 0.0008, max_speed_m_s: float = 0.0015):
        self.window_s = float(window_s)
        self.min_samples = int(min_samples)
        self.max_span_m = float(max_span_m)
        self.max_speed_m_s = float(max_speed_m_s)
        self.samples: deque[tuple[float, np.ndarray]] = deque()
        self.locked: np.ndarray | None = None

    def reset(self):
        self.samples.clear()
        self.locked = None

    def permit(self, stamp_s: float, target_base: np.ndarray, velocity_base: np.ndarray | None) -> bool:
        if velocity_base is None or not np.isfinite(velocity_base).all():
            self.samples.clear()
            return False
        if abs(float(velocity_base[1])) > self.max_speed_m_s:
            self.samples.clear()
            return False
        if self.locked is not None and float(np.linalg.norm(target_base - self.locked)) > 0.0012:
            return False
        if not self.samples or stamp_s > self.samples[-1][0]:
            self.samples.append((float(stamp_s), np.asarray(target_base, dtype=float).copy()))
        while self.samples and stamp_s - self.samples[0][0] > self.window_s:
            self.samples.popleft()
        if len(self.samples) < self.min_samples or self.samples[-1][0] - self.samples[0][0] < 0.20:
            return False
        pts = np.array([p for _, p in self.samples], dtype=float)
        return float(np.max(np.ptp(pts, axis=0))) <= self.max_span_m


@dataclass(frozen=True)
class TargetObservation:
    stamp: float
    socket_base: np.ndarray
    tip_base: np.ndarray
    plane_rms_m: float | None = None
    entry_source: str = "external_pose"
    entry_check_m: float | None = None


@dataclass(frozen=True)
class InsertionConfig:
    follow_seconds: float = 1.5
    preapproach_gap_m: float = 0.05
    entry_gap_m: float = 0.003
    hold_gap_m: float = 0.015
    pin_entry_depth_m: float = 0.0015
    insertion_depth_m: float = 0.012
    insertion_hold_s: float = 0.5
    phase_timeout_s: float = 30.0
    max_observation_age_s: float = 0.40
    max_prediction_s: float = 0.12
    alignment_hold_s: float = 0.25
    fine_tolerance_m: float = 0.0006
    metric_tolerance_m: float = 0.0015
    kp_s: float = 2.0
    max_xy_speed_m_s: float = 0.025
    max_z_speed_m_s: float = 0.012
    approach_speed_m_s: float = 0.008
    insertion_speed_m_s: float = 0.002
    max_accel_m_s2: float = 0.08
    max_command_lead_m: float = 0.006
    workspace_half_m: tuple[float, float, float] = (0.10, 0.12, 0.06)
    stop_at: str = "preapproach"

    def validate(self):
        for f in fields(self):
            val = getattr(self, f.name)
            if f.name in ("workspace_half_m", "stop_at"):
                continue
            if not np.isfinite(val) or val <= 0:
                raise ValueError(f"{f.name} must be finite and positive")
        half = np.asarray(self.workspace_half_m, dtype=float)
        if half.shape != (3,) or not np.isfinite(half).all() or np.any(half <= 0):
            raise ValueError("workspace_half_m must contain 3 finite positive values")
        if self.stop_at not in STOP_AT:
            raise ValueError(f"Unknown stop_at: {self.stop_at}")
        if self.stop_at == "pin_entry" and self.pin_entry_depth_m > 0.002:
            raise ValueError("Shallow pin_entry depth must be <= 2 mm")


class GroundPinInsertion:
    """Fixed-attitude PBVS ground-pin insertion controller accepting any Base-frame target."""

    def __init__(self, config: InsertionConfig, reference_tool: np.ndarray, tip_in_tool_m: np.ndarray,
                 *, y_reference="initial", y_offset_mm=0.):
        if y_reference not in ("initial", "flange", "tip") or not np.isfinite(y_offset_mm):
            raise ValueError("Invalid Y reference or offset")
        self.y_reference = y_reference
        self.y_offset_m = y_offset_mm / 1000.
        config.validate()
        self.cfg = config
        self.reference_tool = rigid(reference_tool)
        self.tip_in_tool_m = np.asarray(tip_in_tool_m, dtype=float).copy()
        half = np.asarray(config.workspace_half_m, dtype=float)
        self.minimum = self.reference_tool[:3, 3] - half
        self.maximum = self.reference_tool[:3, 3] + half
        self.stage = "idle"
        self.reason = "idle"
        self.phase_started = 0.0
        self.aligned_since: float | None = None
        self.depth_since: float | None = None
        self.depth_reached = False
        self.entry_frames = 0
        self.entry_frame: float | None = None
        self.observation: tuple[TargetObservation, float] | None = None
        self.follower: SingleAxisYFollower | None = None
        self.command = self.reference_tool.copy()
        self.velocity = np.zeros(3, dtype=float)

    def observe(self, obs: TargetObservation, socket_vy_m_s: float):
        self.observation = (obs, float(socket_vy_m_s))
        if self.follower is not None:
            self.follower.update_observation(obs.stamp, float(obs.socket_base[1]), float(socket_vy_m_s))

    def check_tool(self, tool: np.ndarray):
        if np.any(tool[:3, 3] < self.minimum) or np.any(tool[:3, 3] > self.maximum):
            raise ValueError("Tool 0 left the taught workspace")
        angular = Rotation.from_matrix(self.reference_tool[:3, :3].T @ tool[:3, :3]).magnitude()
        if angular > np.deg2rad(1.0):
            raise ValueError("Tool attitude differs from the fixed attitude")

    def transition(self, stage: str, now: float):
        self.stage, self.reason, self.phase_started = stage, "ok", float(now)
        self.aligned_since = None

    def abort(self, reason: str):
        self.stage, self.reason = "aborted", str(reason)
        self.velocity[:] = 0.0

    def stop(self):
        self.stage, self.reason = "stopped", "operator_stop"
        self.velocity[:] = 0.0

    def start(self, now: float, tool: np.ndarray):
        tool = rigid(tool)
        if self.stage not in ("idle", "aborted", "stopped"):
            raise ValueError("A pipeline is already running")
        if self.observation is None or not 0.0 <= now - self.observation[0].stamp <= self.cfg.max_observation_age_s:
            raise ValueError("Fresh socket observation is required")
        self.check_tool(tool)
        obs, vy = self.observation
        start_gap = float(obs.socket_base[0] - obs.tip_base[0])
        if not self.cfg.entry_gap_m <= start_gap <= 0.15:
            raise ValueError("Start with a visible positive axial gap of 3 to 150 mm")
        self.command = tool.copy()
        self.velocity[:] = 0.0
        self.depth_reached = False
        self.depth_since = self.aligned_since = None
        self.entry_frames = 0
        self.entry_frame = None
        # Signed offset is relative to the socket in Base Y. ServoP controls the flange.
        offset = self.y_offset_m
        if self.y_reference == "initial":
            offset = tool[1, 3] - float(obs.socket_base[1])
        elif self.y_reference == "tip":
            offset -= float((tool[:3, :3] @ self.tip_in_tool_m)[1])
        if not self.minimum[1] <= float(obs.socket_base[1]) + offset <= self.maximum[1]:
            raise ValueError("Y follow target outside taught workspace")
        self.follower = SingleAxisYFollower(
            tool[1, 3],
            offset,
            YFollowerConfig(
                kp_s=self.cfg.kp_s,
                max_speed_m_s=self.cfg.max_xy_speed_m_s,
                max_accel_m_s2=self.cfg.max_accel_m_s2,
                y_min_m=float(self.minimum[1]),
                y_max_m=float(self.maximum[1]),
                max_obs_age_s=self.cfg.max_observation_age_s,
                max_prediction_s=self.cfg.max_prediction_s,
                velocity_deadband_m_s=0.0005,
                max_lead_m=self.cfg.max_command_lead_m,
            ),
        )
        self.follower.update_observation(obs.stamp, float(obs.socket_base[1]), vy)
        self.transition("following", now)

    def _hold_gap(self) -> float | None:
        if self.stage == "preapproach_hold" or self.cfg.stop_at == "preapproach":
            return self.cfg.hold_gap_m
        if self.stage == "aligned_hold" or self.cfg.stop_at == "near_hole":
            return self.cfg.entry_gap_m
        return None

    def step(self, now: float, dt: float, tool: np.ndarray, *, entry_permitted: bool = True) -> dict:
        if self.stage in ("idle", "aborted", "stopped"):
            return {"stage": self.stage, "reason": self.reason, "command": None}
        try:
            if not 0.001 <= dt <= 0.15 or not np.isfinite(dt):
                raise ValueError("Servo tick delayed")
            tool = rigid(tool)
            self.check_tool(tool)
            obs, vy = self.observation
            age = float(now) - obs.stamp
            if not -0.01 <= age <= self.cfg.max_observation_age_s:
                raise ValueError("Socket observation expired")
            if self.stage not in HOLD_STAGES and now - self.phase_started > self.cfg.phase_timeout_s:
                raise ValueError("Pipeline phase timed out")

            target = np.asarray(obs.socket_base, dtype=float).copy()
            target[1] += vy * float(np.clip(age, 0.0, self.cfg.max_prediction_s))
            shallow = self.cfg.stop_at == "pin_entry"
            tip_base = (tool @ np.r_[self.tip_in_tool_m, 1.0])[:3]

            if shallow:
                if (obs.plane_rms_m is not None and obs.plane_rms_m > 0.0025) or abs(vy) > self.cfg.max_xy_speed_m_s:
                    raise ValueError("S2 rejected socket measurement or target speed")
                if age > self.cfg.max_prediction_s:
                    if self.stage in ("inserting", "inserted_following") or age > 0.20 or abs(vy) > 0.002:
                        raise ValueError("S2 stale observation during motion or entry")
                    self.entry_frames = 0
                    self.aligned_since = None
                    self.velocity[:] = 0.0
                    self.command[:3, 3] = tool[:3, 3]
                    return {"stage": self.stage, "reason": "waiting_for_fresh_frame", "command": None, "gap_m": float(target[0] - tip_base[0])}

            gap = float(target[0] - tip_base[0])
            insertion_depth = max(0.0, -gap)
            depth_goal = self.cfg.pin_entry_depth_m if shallow else self.cfg.insertion_depth_m
            if shallow and self.stage == "inserted_following" and insertion_depth < depth_goal - 0.0007:
                raise ValueError("Ground pin lost geometric engagement")
            if shallow and insertion_depth > depth_goal + 0.0007:
                raise ValueError("Ground pin exceeded shallow entry limit")
            if shallow and self.stage in ("inserting", "inserted_following") and not entry_permitted:
                raise ValueError("S2 station moved or stop could not be verified")

            entry_ready = False
            rates = np.zeros(3, dtype=float)
            lateral_error = target[[1, 2]] - tip_base[[1, 2]]

            if self.stage in ("following", "following_hold"):
                follow = self.follower.step(now, dt, float(tool[1, 3]))
                rates[1] = follow.v_cmd_m_s
                if follow.clamped_limit or follow.reason != "ok":
                    raise ValueError(f"Y follow stopped: {follow.reason}")
                synchronized = (follow.y_error_m is not None
                                and abs(follow.y_error_m) <= self.cfg.metric_tolerance_m
                                and abs(follow.v_cmd_m_s - vy) <= 0.002)
                self.aligned_since = (now if self.aligned_since is None else self.aligned_since) if synchronized else None
                if (self.stage == "following"
                        and now - self.phase_started >= self.cfg.follow_seconds
                        and self.aligned_since is not None
                        and now - self.aligned_since >= self.cfg.alignment_hold_s):
                    if self.cfg.stop_at == "follow":
                        self.transition("following_hold", now)
                    else:
                        self.follower.y_offset_m = -float(tip_base[1] - tool[1, 3])
                        self.transition("pbvs_approach" if shallow else "coarse_approach", now)
            elif self.stage == "coarse_approach":
                follow = self.follower.step(now, dt, float(tool[1, 3]))
                rates[1] = follow.v_cmd_m_s
                rates[2] = self.cfg.kp_s * float(target[2] - tip_base[2])
                if gap > self.cfg.preapproach_gap_m:
                    rates[0] = self.cfg.kp_s * (gap - self.cfg.preapproach_gap_m)
                    if (abs(gap - self.cfg.preapproach_gap_m) < self.cfg.metric_tolerance_m
                            and float(np.linalg.norm(lateral_error)) < self.cfg.metric_tolerance_m):
                        self.transition("pbvs_approach", now)
                else:
                    self.transition("pbvs_approach", now)
            else:
                rates[1] = self.cfg.kp_s * float(lateral_error[0]) + vy
                rates[2] = self.cfg.kp_s * float(lateral_error[1])
                if shallow:
                    aligned = bool(
                        float(np.linalg.norm(lateral_error)) <= self.cfg.fine_tolerance_m
                        and (obs.plane_rms_m is None or obs.plane_rms_m <= 0.002)
                        and (obs.entry_check_m is None or obs.entry_check_m <= 0.0008)
                    )
                    if not aligned:
                        self.entry_frames = 0
                    elif self.entry_frame != obs.stamp:
                        self.entry_frames += 1
                        self.entry_frame = obs.stamp
                else:
                    aligned = bool(float(np.max(np.abs(lateral_error))) <= self.cfg.metric_tolerance_m)
                self.aligned_since = (now if self.aligned_since is None else self.aligned_since) if aligned else None
                settled = aligned and self.aligned_since is not None and (now - self.aligned_since >= self.cfg.alignment_hold_s)
                if shallow:
                    settled = settled and self.entry_frames >= 4

                hold_gap = self._hold_gap()
                if self.stage == "pbvs_approach":
                    target_gap = self.cfg.hold_gap_m if self.cfg.stop_at == "preapproach" else self.cfg.entry_gap_m
                    if settled:
                        rates[0] = min(self.cfg.approach_speed_m_s, self.cfg.kp_s * max(0.0, gap - target_gap))
                        if gap < target_gap - self.cfg.metric_tolerance_m:
                            rates[0] = max(-self.cfg.approach_speed_m_s, self.cfg.kp_s * (gap - target_gap))
                    if settled and abs(gap - target_gap) < (0.0004 if shallow else self.cfg.metric_tolerance_m):
                        if self.cfg.stop_at == "preapproach":
                            self.transition("preapproach_hold", now)
                        elif self.cfg.stop_at == "near_hole":
                            self.transition("aligned_hold", now)
                        elif entry_permitted:
                            self.transition("inserting", now)
                        else:
                            entry_ready = True
                            rates[0] = 0.0
                            self.velocity[0] = 0.0
                            self.command[0, 3] = tool[0, 3]
                elif self.stage == "inserting":
                    if settled:
                        rates[0] = min(self.cfg.insertion_speed_m_s, self.cfg.kp_s * max(0.0, gap + depth_goal))
                    reached = insertion_depth >= depth_goal - (0.00025 if shallow else self.cfg.metric_tolerance_m)
                    self.depth_since = (now if self.depth_since is None else self.depth_since) if (reached and settled) else None
                    if self.depth_since is not None and now - self.depth_since >= self.cfg.insertion_hold_s:
                        self.depth_reached = True
                        self.transition("inserted_following", now)
                elif self.stage in ("preapproach_hold", "aligned_hold", "inserted_following"):
                    if self.stage != "inserted_following" and hold_gap is not None and settled:
                        rates[0] = float(np.clip(self.cfg.kp_s * (gap - hold_gap),
                                                 -self.cfg.approach_speed_m_s, self.cfg.approach_speed_m_s))
                    elif self.stage == "inserted_following":
                        rates[0] = 0.0

            limits = np.array([self.cfg.approach_speed_m_s, self.cfg.max_xy_speed_m_s, self.cfg.max_z_speed_m_s])
            rates = np.clip(rates, -limits, limits)
            max_dv = self.cfg.max_accel_m_s2 * dt
            self.velocity += np.clip(rates - self.velocity, -max_dv, max_dv)
            next_xyz = self.command[:3, 3] + self.velocity * dt
            next_xyz = np.clip(next_xyz, tool[:3, 3] - self.cfg.max_command_lead_m, tool[:3, 3] + self.cfg.max_command_lead_m)
            next_xyz = np.clip(next_xyz, self.minimum, self.maximum)
            self.command[:3, :3] = self.reference_tool[:3, :3]
            self.command[:3, 3] = next_xyz
            return {
                "stage": self.stage,
                "reason": self.reason,
                "command": self.command.copy(),
                "gap_m": gap,
                "lateral_norm_m": float(np.linalg.norm(lateral_error)),
                "entry_ready": entry_ready,
                "geometric_depth_reached": self.depth_reached,
                "physical_success_verified": False,
            }
        except Exception as exc:
            self.abort(str(exc))
            return {"stage": self.stage, "reason": self.reason, "command": None}


def lateral_velocity(force, gain_m_s_per_n: float, limit_m_s: float) -> np.ndarray:
    """Admittance helper for S3 lateral compliance."""
    f = np.asarray(force, dtype=float)
    lim = abs(float(limit_m_s))
    return np.clip(float(gain_m_s_per_n) * f, -lim, lim)


def axial_insert_speed(nominal_m_s: float, force_along_axis_n: float,
                       desired_magnitude_n: float, gain: float, retract_limit_m_s: float) -> float:
    """Admittance helper for S3 axial force-limited insertion."""
    nominal = float(nominal_m_s)
    desired_reaction = -abs(float(desired_magnitude_n))
    adjusted = nominal + float(gain) * (float(force_along_axis_n) - desired_reaction)
    return float(min(nominal, max(-abs(float(retract_limit_m_s)), adjusted)))
