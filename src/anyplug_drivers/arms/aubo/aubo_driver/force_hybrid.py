"""AUBO ARCS admittance force-hybrid insertion engine over HTTP JSON-RPC.

Maps a Flexiv-style multi-waypoint ForceHybrid request onto AUBO's native
ForceControl admittance stack (`setDynamicModel`, `setTargetForce`,
`fcSetSensorLimits`, `fcEnable`, `fcDisable`) combined with `moveLine`.
"""
from dataclasses import dataclass
from math import asin, atan2, dist, isfinite, sqrt
from threading import Event, Lock
from time import monotonic, sleep

from . import engine
from .protocol import require, six
from .telemetry import base_wrench_to_tcp

DEFAULT_LINEAR_VEL = 0.05       # m/s
DEFAULT_LINEAR_ACC = 0.20       # m/s^2
DEFAULT_TIMEOUT_MS = 30000      # ms when timeout_ms <= 0
DEFAULT_FORCE_LIN_VEL = 0.20    # m/s
DEFAULT_FORCE_ROT_VEL = 0.50    # rad/s
POLL_INTERVAL_S = 0.02          # 50 Hz polling
STOP_JOINT_ACC = 2.0            # rad/s^2

# Nominal Cartesian admittance scaling constants matching AUBO iS7 examples:
#   Translation: M=20 kg, K_max=2000 N/m, D_base in [200, 800] N*s/m
#   Rotation:    M=2 kg*m^2, K_max=100 N*m/rad, D_base in [10, 40] N*m*s/rad
NOMINAL_M_TRANS = 20.0
NOMINAL_M_ROT = 2.0
NOMINAL_K_MAX_TRANS = 2000.0
NOMINAL_K_MAX_ROT = 100.0
NOMINAL_D_MIN_TRANS = 200.0
NOMINAL_D_SPAN_TRANS = 600.0
NOMINAL_D_MIN_ROT = 10.0
NOMINAL_D_SPAN_ROT = 30.0

AUBO_OK = 0
AUBO_BUSY = 3
AUBO_REQUEST_IGNORE = 13
AUBO_INST_QUEUED = 100

VALID_FRAME_TYPES = ("NONE", "POINT_FORCE", "FRAME_FORCE", "MOTION_FORCE", "TOOL_FORCE")

FC_PREFLIGHT_READS = {
    "model": "rob1.RobotConfig.getRobotType",
    "variant": "rob1.RobotConfig.getRobotSubType",
    "has_ft_sensor": "rob1.RobotConfig.hasTcpForceSensor",
    "tcp_offset": "rob1.RobotConfig.getTcpOffset",
    "tcp_speed_limit": "rob1.RobotConfig.getLimitTcpMaxSpeed",
    "operation": "rob1.RobotManage.getOperationalMode",
    "handguide": "rob1.RobotManage.isHandguideEnabled",
    "simulation": "rob1.RobotManage.isSimulationEnabled",
    "mode": "rob1.RobotState.getRobotModeType",
    "safety": "rob1.RobotState.getSafetyModeType",
    "tcp_pose": "rob1.RobotState.getTcpPose",
    "tcp_force": "rob1.RobotState.getTcpForce",
    "steady": "rob1.RobotState.isSteady",
    "inside": "rob1.RobotState.isWithinSafetyLimits",
    "queue": "rob1.MotionControl.getQueueSize",
    "exec": "rob1.MotionControl.getExecId",
    "speed_fraction": "rob1.MotionControl.getSpeedFraction",
    "fc_enabled": "rob1.ForceControl.isFcEnabled",
    "sensor_limits": "rob1.ForceControl.getFcSensorLimits",
    "runtime": "RuntimeMachine.getStatus",
}

FC_POLL_READS = {
    "mode": "rob1.RobotState.getRobotModeType",
    "safety": "rob1.RobotState.getSafetyModeType",
    "tcp_pose": "rob1.RobotState.getTcpPose",
    "tcp_force": "rob1.RobotState.getTcpForce",
    "queue": "rob1.MotionControl.getQueueSize",
    "exec": "rob1.MotionControl.getExecId",
    "fc_enabled": "rob1.ForceControl.isFcEnabled",
}


def _batch_read(address, reads):
    batch = [engine._message(method, [], i) for i, method in enumerate(reads.values())]
    rows = engine._post(address, batch)
    require(isinstance(rows, list) and len(rows) == len(batch), "Incomplete controller status reply.")
    by_id = {row["id"]: row for row in rows if isinstance(row, dict) and "id" in row}
    return {name: engine._result(by_id[i], i) for i, name in enumerate(reads)}


def _call(address, method, params=None):
    return engine._result(engine._post(address, engine._message(method, [] if params is None else params, 1)), 1)


def quat_to_rpy(qx, qy, qz, qw):
    """Convert quaternion (x, y, z, w) to AUBO extrinsic-XYZ (RPY) radians."""
    vals = (qx, qy, qz, qw)
    require(all(type(v) in (int, float) and isfinite(v) for v in vals),
            "Pose quaternion must contain finite numbers.")
    norm = sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    require(norm >= 1e-9, "Pose quaternion norm is zero.")
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    rx = atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if sinp >= 1.0:
        ry = 1.5707963267948966
    elif sinp <= -1.0:
        ry = -1.5707963267948966
    else:
        ry = asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    rz = atan2(siny_cosp, cosy_cosp)
    return (rx, ry, rz)


def pose_msg_to_aubo(pose_msg):
    """Convert geometry_msgs/Pose to AUBO [x, y, z, rx, ry, rz] (m, rad)."""
    pos = (float(pose_msg.position.x), float(pose_msg.position.y), float(pose_msg.position.z))
    require(all(isfinite(v) for v in pos), "Pose position must contain finite numbers.")
    rpy = quat_to_rpy(float(pose_msg.orientation.x), float(pose_msg.orientation.y),
                      float(pose_msg.orientation.z), float(pose_msg.orientation.w))
    return [pos[0], pos[1], pos[2], rpy[0], rpy[1], rpy[2]]


def parse_zone_radius(text):
    """Parse Flexiv zone string ('Z50' -> 0.05m) or numeric metre string."""
    raw = (text or "").strip()
    if not raw:
        return 0.0
    upper = raw.upper()
    if upper.startswith("Z"):
        try:
            radius = float(upper[1:]) / 1000.0
        except ValueError as exc:
            raise ValueError(f"Invalid zone_radius: {raw}") from exc
    else:
        try:
            radius = float(raw)
        except ValueError as exc:
            raise ValueError(f"Invalid zone_radius: {raw}") from exc
    require(isfinite(radius) and 0.0 <= radius <= 0.5, "zone_radius must be in [0, 0.5] m.")
    return radius


def resolve_force_coord(text, tcp_offset, current_tcp_pose):
    """Map Flexiv/AUBO force_coord string to (feature_6d, TaskFrameType str)."""
    raw = (text or "").strip()
    if not raw:
        return list(tcp_offset), "TOOL_FORCE"

    tokens = raw.split()
    custom_pose = None
    if len(tokens) >= 6:
        try:
            candidate = [float(t) for t in tokens[:6]]
            if all(isfinite(v) for v in candidate):
                custom_pose = candidate
                tokens = tokens[6:]
        except ValueError:
            pass

    tag = " ".join(t.upper() for t in tokens).strip()
    nonzero_custom = custom_pose is not None and any(abs(v) > 1e-12 for v in custom_pose)

    if tag in ("", "TCP", "TCP ONLINE", "TOOL_FORCE"):
        feature = custom_pose if nonzero_custom else list(tcp_offset)
        return feature, "TOOL_FORCE"
    if tag in ("FLANGE", "TOOL"):
        feature = custom_pose if nonzero_custom else [0.0] * 6
        return feature, "TOOL_FORCE"
    if tag in ("BASE", "WORLD", "WORLD WORLD_ORIGIN", "NONE"):
        return [0.0] * 6, "NONE"
    if tag in ("FRAME", "FRAME_FORCE", "TCP START", "CURRENT_TCP", "TCP STATIC"):
        feature = custom_pose if nonzero_custom else list(current_tcp_pose)
        return feature, "FRAME_FORCE"
    if tag in ("MOTION", "MOTION_FORCE"):
        feature = custom_pose if nonzero_custom else [0.0] * 6
        return feature, "MOTION_FORCE"
    if tag == "POINT_FORCE":
        feature = custom_pose if nonzero_custom else list(current_tcp_pose)
        return feature, "POINT_FORCE"

    raise ValueError(f"Unsupported force_coord: '{raw}'")


def build_segments(target_pose_6d, waypoint_poses_6d, waypoint_wrenches, target_wrench):
    """Pair each waypoint and the final target pose with its 6-DOF wrench."""
    require(six(target_pose_6d), "Invalid target_pose.")
    target_w = [float(v) for v in target_wrench]
    require(six(target_w), "target_wrench must contain 6 finite values.")

    wps = list(waypoint_poses_6d)
    for idx, wp in enumerate(wps):
        require(six(wp), f"Invalid waypoint[{idx}].")

    ww = [float(v) for v in waypoint_wrenches]
    require(all(isfinite(v) for v in ww), "waypoint_wrenches must contain finite values.")

    n_wp = len(wps)
    segments = []
    if len(ww) == 0:
        for wp in wps:
            segments.append((list(wp), list(target_w)))
        segments.append((list(target_pose_6d), list(target_w)))
        return segments

    if len(ww) == 6 * n_wp:
        for i, wp in enumerate(wps):
            segments.append((list(wp), ww[6 * i:6 * (i + 1)]))
        segments.append((list(target_pose_6d), list(target_w)))
        return segments

    if len(ww) == 6 * (n_wp + 1):
        for i, wp in enumerate(wps):
            segments.append((list(wp), ww[6 * i:6 * (i + 1)]))
        segments.append((list(target_pose_6d), ww[6 * n_wp:6 * (n_wp + 1)]))
        return segments

    raise ValueError(
        f"waypoint_wrenches length ({len(ww)}) must be 0, 6*len(waypoints) ({6 * n_wp}), "
        f"or 6*(len(waypoints)+1) ({6 * (n_wp + 1)})."
    )


def compute_admittance(
    force_axis,
    wrench,
    stiffness_scale,
    damping_scale,
    admittance_m=None,
    admittance_d=None,
    admittance_k=None,
):
    """Compute AUBO (compliance, effective_wrench, M, D, K) for one segment.

    Axis modes in `force_axis`:
      0 = position / compliant impedance axis (if stiffness_scale < 1.0 -> admittance spring)
          If this segment specifies a non-zero wrench on axis i, axis i dynamically switches
          to force control for this segment (allowing per-waypoint axis force selection).
      1 = active force-controlled axis (K=0, compliance=True, commanded wrench applied)
      2 = floating axis (K=0, compliance=True, wrench=0)
    """
    require(len(force_axis) == 6 and all(int(a) in (0, 1, 2) for a in force_axis),
            "force_axis must contain 6 integers in {0, 1, 2}.")
    require(six(wrench), "wrench must contain 6 finite values.")
    require(six(stiffness_scale), "stiffness_scale must contain 6 finite values.")
    require(six(damping_scale), "damping_scale must contain 6 finite values.")

    stiff = [float(v) for v in stiffness_scale]
    if all(v == 0.0 for v in stiff):
        stiff = [1.0] * 6
    require(all(0.0 <= v <= 1.0 for v in stiff), "stiffness_scale values must be in [0.0, 1.0].")

    damp = [float(v) for v in damping_scale]
    if all(v == 0.0 for v in damp):
        damp = [0.5] * 6
    require(all(0.0 <= v <= 1.0 for v in damp), "damping_scale values must be in [0.0, 1.0].")

    compliance = []
    eff_wrench = []
    m_vec = []
    d_vec = []
    k_vec = []

    for i in range(6):
        is_rot = i >= 3
        axis_mode = int(force_axis[i])
        w_val = float(wrench[i])
        s = stiff[i]
        ds = damp[i]

        m_val = NOMINAL_M_ROT if is_rot else NOMINAL_M_TRANS
        d_base = (NOMINAL_D_MIN_ROT + NOMINAL_D_SPAN_ROT * ds) if is_rot else (
            NOMINAL_D_MIN_TRANS + NOMINAL_D_SPAN_TRANS * ds
        )

        # Dynamic per-waypoint force activation: if a waypoint sets a non-zero force on a mode-0 axis,
        # treat that axis as force-controlled for this segment.
        effective_mode = 1 if (axis_mode == 0 and abs(w_val) > 1e-6) else axis_mode

        if effective_mode == 1:
            compliance.append(True)
            eff_wrench.append(w_val)
            k_val = 0.0
            d_val = d_base
        elif effective_mode == 2:
            compliance.append(True)
            eff_wrench.append(0.0)
            k_val = 0.0
            d_val = d_base
        else:
            eff_wrench.append(0.0)
            if s >= 1.0 - 1e-9:
                compliance.append(False)
                k_val = NOMINAL_K_MAX_ROT if is_rot else NOMINAL_K_MAX_TRANS
                d_val = d_base
            else:
                compliance.append(True)
                k_val = (NOMINAL_K_MAX_ROT * s) if is_rot else (NOMINAL_K_MAX_TRANS * s)
                zeta = 0.8 + 0.8 * ds
                d_val = max(d_base, 2.0 * zeta * sqrt(m_val * k_val))

        m_vec.append(m_val)
        d_vec.append(d_val)
        k_vec.append(k_val)

    # Optional explicit M/D/K overrides
    if admittance_m is not None:
        require(six(admittance_m), "admittance_m must contain 6 finite values.")
        if any(v > 0.0 for v in admittance_m):
            require(all(v > 0.0 for v in admittance_m), "All admittance_m values must be > 0 when specified.")
            m_vec = [float(v) for v in admittance_m]

    if admittance_d is not None:
        require(six(admittance_d), "admittance_d must contain 6 finite values.")
        if any(v > 0.0 for v in admittance_d):
            require(all(v > 0.0 for v in admittance_d), "All admittance_d values must be > 0 when specified.")
            d_vec = [float(v) for v in admittance_d]

    if admittance_k is not None:
        require(six(admittance_k), "admittance_k must contain 6 finite values.")
        if any(v > 0.0 for v in admittance_k):
            require(all(v >= 0.0 for v in admittance_k), "admittance_k values must be >= 0.")
            k_vec = [float(v) for v in admittance_k]
            for i in range(6):
                if k_vec[i] > 0.0 and int(force_axis[i]) == 0:
                    compliance[i] = True

    return compliance, eff_wrench, m_vec, d_vec, k_vec


def compute_speed_limits(max_vel_force_dir, tcp_speed_limit=None):
    """Build 6-axis force-control speed limit vector [vx, vy, vz, wx, wy, wz]."""
    require(len(max_vel_force_dir) == 3 and all(type(v) in (int, float) and isfinite(v) for v in max_vel_force_dir),
            "max_vel_force_dir must contain 3 finite values.")
    lin = []
    cap = float(tcp_speed_limit) if (tcp_speed_limit is not None and isfinite(tcp_speed_limit) and tcp_speed_limit > 0) else 2.0
    for v in max_vel_force_dir:
        val = float(v) if float(v) > 0.0 else DEFAULT_FORCE_LIN_VEL
        lin.append(min(val, cap))
    return lin + [DEFAULT_FORCE_ROT_VEL] * 3


def compute_blend_radii(start_pose, poses, zone_radius):
    """Clamp blend radius on intermediate waypoints to <= 45% of adjacent segment lengths."""
    n = len(poses)
    if n <= 1 or zone_radius <= 0.0:
        return [0.0] * n
    radii = []
    for i in range(n):
        if i == n - 1:
            radii.append(0.0)
            continue
        prev_p = start_pose if i == 0 else poses[i - 1]
        cur_p = poses[i]
        next_p = poses[i + 1]
        d_prev = dist(prev_p[:3], cur_p[:3])
        d_next = dist(cur_p[:3], next_p[:3])
        max_r = 0.45 * min(d_prev, d_next)
        radii.append(min(zone_radius, max_r) if max_r > 1e-4 else 0.0)
    return radii


@dataclass(frozen=True)
class ForceHybridSpec:
    address: str
    segments: tuple           # tuple of (pose_6d, wrench_6d)
    linear_vel: float
    linear_acc: float
    zone_radius: float
    force_coord: str
    force_axis: tuple
    stiffness_scale: tuple
    damping_scale: tuple
    admittance_m: tuple
    admittance_d: tuple
    admittance_k: tuple
    enable_max_wrench: tuple
    max_contact_wrench: tuple
    max_vel_force_dir: tuple
    zero_force_sensor: bool
    timeout_ms: int
    action: str = "ForceHybrid"


@dataclass
class ForceHybridOutcome:
    success: bool
    message: str
    stop_reason: str
    completed_segments: int
    final_tcp_pose: list
    final_tcp_force: list


def from_ros_request(address, request):
    """Validate and convert anyplug_interfaces/srv/AuboForceHybrid.Request into ForceHybridSpec."""
    target_6d = pose_msg_to_aubo(request.target_pose)
    wp_6d = [pose_msg_to_aubo(wp) for wp in request.waypoints]
    segments = build_segments(
        target_6d,
        wp_6d,
        [float(v) for v in request.waypoint_wrenches],
        [float(v) for v in request.target_wrench],
    )

    vel = float(request.linear_vel) if request.linear_vel > 0.0 else DEFAULT_LINEAR_VEL
    acc = float(request.linear_acc) if request.linear_acc > 0.0 else DEFAULT_LINEAR_ACC
    require(isfinite(vel) and vel > 0.0, "linear_vel must be finite and > 0.")
    require(isfinite(acc) and acc > 0.0, "linear_acc must be finite and > 0.")

    zone_radius = parse_zone_radius(request.zone_radius)

    force_axis = tuple(int(v) for v in request.force_axis)
    stiffness_scale = tuple(float(v) for v in request.stiffness_scale)
    damping_scale = tuple(float(v) for v in request.damping_scale)
    admittance_m = tuple(float(v) for v in request.admittance_m)
    admittance_d = tuple(float(v) for v in request.admittance_d)
    admittance_k = tuple(float(v) for v in request.admittance_k)
    enable_max_wrench = tuple(int(v) for v in request.enable_max_wrench)
    max_contact_wrench = tuple(float(v) for v in request.max_contact_wrench)
    max_vel_force_dir = tuple(float(v) for v in request.max_vel_force_dir)

    require(len(enable_max_wrench) == 6, "enable_max_wrench must have 6 elements.")
    require(six(max_contact_wrench), "max_contact_wrench must contain 6 finite values.")
    for i in range(6):
        if enable_max_wrench[i] != 0:
            require(max_contact_wrench[i] > 0.0, f"max_contact_wrench[{i}] must be > 0 when enabled.")

    # Pre-validate admittance calculation for every segment so invalid params fail before touching robot
    for _, wrench in segments:
        compute_admittance(force_axis, wrench, stiffness_scale, damping_scale,
                           admittance_m, admittance_d, admittance_k)
    compute_speed_limits(max_vel_force_dir)

    return ForceHybridSpec(
        address=address,
        segments=tuple((tuple(p), tuple(w)) for p, w in segments),
        linear_vel=vel,
        linear_acc=acc,
        zone_radius=zone_radius,
        force_coord=(request.force_coord or "").strip(),
        force_axis=force_axis,
        stiffness_scale=stiffness_scale,
        damping_scale=damping_scale,
        admittance_m=admittance_m,
        admittance_d=admittance_d,
        admittance_k=admittance_k,
        enable_max_wrench=enable_max_wrench,
        max_contact_wrench=max_contact_wrench,
        max_vel_force_dir=max_vel_force_dir,
        zero_force_sensor=bool(request.zero_force_sensor),
        timeout_ms=int(request.timeout_ms),
    )


def zero_tcp_force_sensor(address, samples=5, interval=0.01):
    """Zero TCP force offset using 1-point payload-compensated calibration at the current pose."""
    g = _batch_read(address, {
        "has_ft_sensor": "rob1.RobotConfig.hasTcpForceSensor",
        "mode": "rob1.RobotState.getRobotModeType",
        "safety": "rob1.RobotState.getSafetyModeType",
        "tcp_pose": "rob1.RobotState.getTcpPose",
        "steady": "rob1.RobotState.isSteady",
        "queue": "rob1.MotionControl.getQueueSize",
        "exec": "rob1.MotionControl.getExecId",
        "fc_enabled": "rob1.ForceControl.isFcEnabled",
    })
    require(g["has_ft_sensor"] is True, "No TCP force sensor available on AUBO controller.")
    require(g["safety"] == "Normal", f"Blocked by safety state: {g['safety']}")
    require(g["mode"] == "Running", f"Requires Running mode (got {g['mode']}).")
    require(g["fc_enabled"] is False, "Cannot zero force sensor while force control is active.")
    require(g["steady"] is True and g["queue"] == 0 and g["exec"] == -1,
            "Robot must be steady before zeroing force sensor.")
    tcp_pose = g["tcp_pose"]
    require(six(tcp_pose), "Invalid TCP pose while zeroing force sensor.")

    acc = [0.0] * 6
    for i in range(samples):
        reading = _call(address, "rob1.RobotState.getTcpForceSensors")
        require(six(reading), "Invalid TCP force sensor reading.")
        for axis in range(6):
            acc[axis] += float(reading[axis])
        if i + 1 < samples:
            sleep(interval)
    avg = [v / samples for v in acc]
    # Use controller's 1-point calibration so configured payload gravity is properly accounted for
    offset = avg
    try:
        cal = _call(address, "rob1.RobotAlgorithm.calibrateTcpForceSensor", [[avg], [list(tcp_pose)]])
        if isinstance(cal, list) and cal and six(cal[0]):
            offset = [float(v) for v in cal[0]]
    except Exception:
        pass
    rc = _call(address, "rob1.RobotConfig.setTcpForceOffset", [offset])
    require(type(rc) == int and rc == AUBO_OK, f"setTcpForceOffset returned {rc}.")
    return offset


def _check_max_wrench(tcp_force, enable_max_wrench, max_contact_wrench):
    if not six(tcp_force):
        return None
    for i in range(6):
        if enable_max_wrench[i] != 0 and max_contact_wrench[i] > 0.0:
            if abs(float(tcp_force[i])) >= max_contact_wrench[i]:
                return i, float(tcp_force[i]), max_contact_wrench[i]
    return None


def _estimate_segment_duration(prev_pose, next_pose, vel, acc, speed_fraction):
    distance = dist(prev_pose[:3], next_pose[:3])
    angle = dist(prev_pose[3:], next_pose[3:])
    span = max(distance, angle * 0.2)
    if span <= 1e-6:
        return 0.05
    frac = max(0.05, min(1.0, float(speed_fraction) if isfinite(speed_fraction) else 1.0))
    peak = min(vel, sqrt(span * acc))
    return (span / max(peak, 1e-6) + peak / max(acc, 1e-6)) / frac


class ForceHybridCommand:
    """Guarded multi-waypoint admittance force-hybrid command for AUBO ARCS."""

    def __init__(self, spec):
        self.req = spec
        self.cancel = Event()
        self.sent = Event()
        self.stopped = Event()
        self.lock = Lock()
        self.stop_lock = Lock()
        self._cleanup_lock = Lock()
        self.stop_error = None
        self._fc_enabled = False
        self._motion_started = False
        self._orig_limits = None

    def _safe_cleanup(self, orig_limits=None):
        with self._cleanup_lock:
            address = self.req.address
            limits_to_restore = orig_limits if orig_limits is not None else self._orig_limits
            if self._motion_started:
                try:
                    _call(address, "rob1.MotionControl.stopJoint", [STOP_JOINT_ACC])
                except Exception:
                    pass
                self._motion_started = False
            if self._fc_enabled:
                for _ in range(4):
                    try:
                        rc = _call(address, "rob1.ForceControl.fcDisable")
                        if rc == AUBO_OK:
                            break
                    except Exception:
                        pass
                    sleep(0.05)
                # Confirm force control disabled and motion queue cleared
                end_wait = monotonic() + 2.0
                while monotonic() < end_wait:
                    try:
                        st = _batch_read(address, {
                            "fc_enabled": "rob1.ForceControl.isFcEnabled",
                            "queue": "rob1.MotionControl.getQueueSize",
                            "exec": "rob1.MotionControl.getExecId",
                        })
                        if st["fc_enabled"] is False and st["queue"] == 0 and st["exec"] == -1:
                            break
                    except Exception:
                        break
                    sleep(0.05)
                self._fc_enabled = False
            if limits_to_restore is not None:
                try:
                    _call(address, "rob1.ForceControl.fcSetSensorLimits", [list(limits_to_restore)])
                except Exception:
                    pass
                self._orig_limits = None

    def _read_final_state(self, fallback_pose, fallback_force):
        try:
            st = _batch_read(self.req.address, {
                "tcp_pose": "rob1.RobotState.getTcpPose",
                "tcp_force": "rob1.RobotState.getTcpForce",
            })
            pose = [float(v) for v in st["tcp_pose"]] if six(st["tcp_pose"]) else list(fallback_pose)
            force = (base_wrench_to_tcp(pose, st["tcp_force"])
                     if six(st["tcp_force"]) and six(pose) else list(fallback_force))
            return pose, force
        except Exception:
            return list(fallback_pose), list(fallback_force)

    def _wait_motion_done(self, deadline, est_duration, last_pose, last_force):
        """Poll until current queued moveLine finishes, or timeout/cancel/safety/force-limit hits.

        Returns (status, message, last_pose, last_force) where status is one of:
          'done' | 'timeout' | 'cancelled' | 'max_wrench'
        """
        seen_active = False
        start_t = monotonic()
        # Allow a short grace window for exec_id to transition away from -1; if the segment
        # was ultra-short and already completed before our first poll, exit after grace.
        grace_s = min(0.45, max(0.18, est_duration + 0.08))

        while True:
            if self.cancel.is_set():
                return "cancelled", "ForceHybrid cancelled by stop request.", last_pose, last_force
            if monotonic() >= deadline:
                return "timeout", "ForceHybrid reached timeout.", last_pose, last_force

            st = _batch_read(self.req.address, FC_POLL_READS)
            if six(st["tcp_pose"]):
                last_pose = [float(v) for v in st["tcp_pose"]]
            if six(st["tcp_force"]):
                last_force = base_wrench_to_tcp(last_pose, st["tcp_force"])

            require(st["safety"] == "Normal", f"Safety state changed during ForceHybrid: {st['safety']}")
            require(st["mode"] == "Running", f"Robot left Running mode during ForceHybrid: {st['mode']}")

            hit = _check_max_wrench(last_force, self.req.enable_max_wrench, self.req.max_contact_wrench)
            if hit is not None:
                axis, val, lim = hit
                return ("max_wrench",
                        f"Max contact wrench exceeded on axis {axis}: |{val:.2f}| >= {lim:.2f}",
                        last_pose, last_force)

            exec_id = st["exec"]
            queue_sz = st["queue"]
            if exec_id != -1 or queue_sz > 0:
                seen_active = True
            elif seen_active or (monotonic() - start_t) >= grace_s:
                return "done", "", last_pose, last_force

            sleep(POLL_INTERVAL_S)

    def run(self):
        spec = self.req
        address = spec.address
        last_pose = [0.0] * 6
        last_force = [0.0] * 6
        orig_limits = None
        completed = 0

        try:
            g = _batch_read(address, FC_PREFLIGHT_READS)
            if six(g["tcp_pose"]):
                last_pose = [float(v) for v in g["tcp_pose"]]
            if six(g["tcp_force"]):
                last_force = base_wrench_to_tcp(last_pose, g["tcp_force"])

            require(g["has_ft_sensor"] is True, "AUBO controller reports no TCP force sensor.")
            require(g["safety"] == "Normal", f"Blocked by safety state: {g['safety']}")
            require(g["mode"] == "Running", f"Requires Running mode (got {g['mode']}).")
            require(g["operation"] in ("Manual", "Automatic"),
                    f"Requires Manual or Automatic mode (got {g['operation']}).")
            require(g["handguide"] is False, "Exit hand-guiding before ForceHybrid.")
            require(g["runtime"] == "Stopped" and g["steady"] is True and g["queue"] == 0 and g["exec"] == -1,
                    "Program or motion already active. Wait for standstill.")
            require(g["inside"] is True, "Controller safety limits are not satisfied.")
            require(g["fc_enabled"] is False, "Force control is already enabled on controller.")

            tcp_limit = g["tcp_speed_limit"]
            require(type(tcp_limit) in (int, float) and isfinite(tcp_limit) and tcp_limit > 0.0,
                    "Controller TCP speed limit unavailable.")
            require(spec.linear_vel <= tcp_limit + 1e-7,
                    f"linear_vel ({spec.linear_vel:g} m/s) exceeds controller limit ({tcp_limit:g} m/s).")

            tcp_offset = g["tcp_offset"]
            require(six(tcp_offset), "Invalid controller TCP offset.")
            feature, frame_type = resolve_force_coord(spec.force_coord, tcp_offset, last_pose)
            speed_limits = compute_speed_limits(spec.max_vel_force_dir, tcp_limit)
            speed_fraction = g["speed_fraction"]

            if spec.zero_force_sensor:
                zero_tcp_force_sensor(address)

            # Precompute admittance config for every segment
            plan = []
            for pose_6d, wrench_6d in spec.segments:
                comp, eff_w, m_vec, d_vec, k_vec = compute_admittance(
                    spec.force_axis,
                    wrench_6d,
                    spec.stiffness_scale,
                    spec.damping_scale,
                    spec.admittance_m,
                    spec.admittance_d,
                    spec.admittance_k,
                )
                plan.append((list(pose_6d), comp, eff_w, m_vec, d_vec, k_vec))

            # Optional controller-side sensor limit update (restored in finally)
            if any(v != 0 for v in spec.enable_max_wrench):
                current_limits = g["sensor_limits"]
                if six(current_limits):
                    orig_limits = [float(v) for v in current_limits]
                    self._orig_limits = orig_limits
                    new_limits = list(orig_limits)
                    for i in range(6):
                        if spec.enable_max_wrench[i] != 0 and spec.max_contact_wrench[i] > 0.0:
                            new_limits[i] = float(spec.max_contact_wrench[i])
                    rc = _call(address, "rob1.ForceControl.fcSetSensorLimits", [new_limits])
                    require(type(rc) == int and rc == AUBO_OK, f"fcSetSensorLimits returned {rc}.")

            with self.lock:
                require(not self.cancel.is_set(), "Cancelled before dispatch.")
                self.sent.set()

            timeout_ms = spec.timeout_ms if spec.timeout_ms > 0 else DEFAULT_TIMEOUT_MS
            time_cap = spec.timeout_ms > 0
            deadline = monotonic() + timeout_ms / 1000.0

            # Check whether all segments share identical admittance params so corner blending can be used
            first_cfg = plan[0][1:]
            uniform_fc = all(seg[1:] == first_cfg for seg in plan[1:])
            use_blended_queue = uniform_fc and len(plan) > 1 and spec.zone_radius > 0.0

            if use_blended_queue:
                comp, eff_w, m_vec, d_vec, k_vec = first_cfg
                needs_fc = any(comp)
                if needs_fc:
                    rc = _call(address, "rob1.ForceControl.setDynamicModel", [m_vec, d_vec, k_vec])
                    require(type(rc) == int and rc == AUBO_OK, f"setDynamicModel returned {rc}.")
                    rc = _call(address, "rob1.ForceControl.setTargetForce",
                               [feature, comp, eff_w, speed_limits, frame_type])
                    require(type(rc) == int and rc == AUBO_OK, f"setTargetForce returned {rc}.")

                poses = [seg[0] for seg in plan]
                radii = compute_blend_radii(last_pose, poses, spec.zone_radius)
                est_total = 0.0
                prev_p = last_pose
                queued_any = False
                for pose_6d, radius in zip(poses, radii):
                    rc = _call(address, "rob1.MotionControl.moveLine",
                               [pose_6d, spec.linear_acc, spec.linear_vel, radius, 0.0])
                    if rc in (AUBO_OK, AUBO_INST_QUEUED):
                        queued_any = True
                        self._motion_started = True
                    elif rc not in (AUBO_REQUEST_IGNORE, -AUBO_REQUEST_IGNORE):
                        require(False, f"moveLine returned {rc}.")
                    est_total += _estimate_segment_duration(prev_p, pose_6d, spec.linear_vel, spec.linear_acc, speed_fraction)
                    prev_p = pose_6d

                if needs_fc and queued_any:
                    rc = _call(address, "rob1.ForceControl.fcEnable")
                    require(type(rc) == int and rc == AUBO_OK, f"fcEnable returned {rc}.")
                    self._fc_enabled = True

                if queued_any:
                    status, msg, last_pose, last_force = self._wait_motion_done(deadline, est_total, last_pose, last_force)
                else:
                    status, msg = "done", ""

                if status == "done":
                    completed = len(plan)
                    return self._finish(True, f"ForceHybrid reached target ({completed}/{len(plan)} segments).",
                                        "reached_target", completed, last_pose, last_force, orig_limits)
                return self._finish_interrupt(status, msg, time_cap, timeout_ms, completed, last_pose, last_force, orig_limits)

            # Segment-by-segment execution under one continuous fcEnable session (supports per-waypoint wrenches!)
            prev_cfg = None
            prev_pose = last_pose
            for idx, (pose_6d, comp, eff_w, m_vec, d_vec, k_vec) in enumerate(plan):
                if self.cancel.is_set():
                    return self._finish_interrupt("cancelled", "ForceHybrid cancelled by stop request.",
                                                  time_cap, timeout_ms, completed, last_pose, last_force, orig_limits)
                if monotonic() >= deadline:
                    return self._finish_interrupt("timeout", "ForceHybrid reached timeout.",
                                                  time_cap, timeout_ms, completed, last_pose, last_force, orig_limits)

                needs_fc = any(comp)
                mdk = (m_vec, d_vec, k_vec)
                if needs_fc:
                    if prev_cfg is None or prev_cfg[2] != mdk:
                        rc = _call(address, "rob1.ForceControl.setDynamicModel", [m_vec, d_vec, k_vec])
                        require(type(rc) == int and rc == AUBO_OK, f"setDynamicModel (segment {idx}) returned {rc}.")
                    if prev_cfg is None or prev_cfg[0] != comp or prev_cfg[1] != eff_w:
                        rc = _call(address, "rob1.ForceControl.setTargetForce",
                                   [feature, comp, eff_w, speed_limits, frame_type])
                        require(type(rc) == int and rc == AUBO_OK, f"setTargetForce (segment {idx}) returned {rc}.")
                    prev_cfg = (comp, eff_w, mdk)
                elif self._fc_enabled:
                    rc = _call(address, "rob1.ForceControl.fcDisable")
                    require(type(rc) == int and rc == AUBO_OK, f"fcDisable (segment {idx}) returned {rc}.")
                    self._fc_enabled = False
                    prev_cfg = None

                rc = _call(address, "rob1.MotionControl.moveLine",
                           [pose_6d, spec.linear_acc, spec.linear_vel, 0.0, 0.0])
                if rc in (AUBO_REQUEST_IGNORE, -AUBO_REQUEST_IGNORE):
                    # Waypoint coincides with current pose; treat segment as already reached
                    completed += 1
                    prev_pose = pose_6d
                    continue
                require(type(rc) == int and rc in (AUBO_OK, AUBO_INST_QUEUED),
                        f"moveLine (segment {idx}) returned {rc}.")
                self._motion_started = True

                # Follow AUBO official convention: start moveLine first, then enable force control once
                if needs_fc and not self._fc_enabled:
                    rc = _call(address, "rob1.ForceControl.fcEnable")
                    require(type(rc) == int and rc == AUBO_OK, f"fcEnable returned {rc}.")
                    self._fc_enabled = True

                est_dur = _estimate_segment_duration(prev_pose, pose_6d, spec.linear_vel, spec.linear_acc, speed_fraction)
                status, msg, last_pose, last_force = self._wait_motion_done(deadline, est_dur, last_pose, last_force)
                if status != "done":
                    return self._finish_interrupt(status, msg, time_cap, timeout_ms, completed, last_pose, last_force, orig_limits)

                completed += 1
                prev_pose = pose_6d

            return self._finish(True, f"ForceHybrid reached target ({completed}/{len(plan)} segments).",
                                "reached_target", completed, last_pose, last_force, orig_limits)
        except Exception as exc:
            self._safe_cleanup(orig_limits)
            final_pose, final_force = self._read_final_state(last_pose, last_force)
            return ForceHybridOutcome(
                success=False,
                message=f"ForceHybrid error: {exc}",
                stop_reason="error",
                completed_segments=completed,
                final_tcp_pose=final_pose,
                final_tcp_force=final_force,
            )

    def _finish(self, success, message, stop_reason, completed, last_pose, last_force, orig_limits):
        self._safe_cleanup(orig_limits)
        final_pose, final_force = self._read_final_state(last_pose, last_force)
        return ForceHybridOutcome(
            success=success,
            message=message,
            stop_reason=stop_reason,
            completed_segments=completed,
            final_tcp_pose=final_pose,
            final_tcp_force=final_force,
        )

    def _finish_interrupt(self, status, msg, time_cap, timeout_ms, completed, last_pose, last_force, orig_limits):
        if status == "timeout":
            if time_cap:
                return self._finish(
                    True,
                    f"ForceHybrid reached time cap ({timeout_ms} ms) after {completed}/{len(self.req.segments)} segments.",
                    "timeout_cap",
                    completed,
                    last_pose,
                    last_force,
                    orig_limits,
                )
            return self._finish(
                False,
                f"ForceHybrid timed out ({timeout_ms} ms) after {completed}/{len(self.req.segments)} segments.",
                "timeout",
                completed,
                last_pose,
                last_force,
                orig_limits,
            )
        if status == "cancelled":
            return self._finish(False, msg or "ForceHybrid cancelled.", "cancelled",
                                completed, last_pose, last_force, orig_limits)
        return self._finish(False, msg or "ForceHybrid interrupted.", status,
                            completed, last_pose, last_force, orig_limits)

    def stop(self):
        with self.stop_lock:
            if self.stopped.is_set():
                require(self.stop_error is None, self.stop_error or "Stop failed")
                return "ForceHybrid standstill confirmed"
            try:
                with self.lock:
                    self.cancel.set()
                    sent = self.sent.is_set()
                if sent:
                    self._safe_cleanup()
                    return "ForceHybrid stopped and force control disabled"
                return "Pending ForceHybrid cancelled"
            except Exception as exc:
                self.stop_error = str(exc)
                raise
            finally:
                self.stopped.set()
