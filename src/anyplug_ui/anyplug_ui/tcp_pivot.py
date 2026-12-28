"""Fixed-point TCP calibration in flange coordinates. Distances are millimetres."""
import math

import numpy as np


DEFAULT_RMS_MM = 3.0
DEFAULT_MAX_MM = 3.0
CHECK_LIMIT_MM = DEFAULT_MAX_MM
TRIM_STOP_MM = DEFAULT_MAX_MM  # Independent of the operator acceptance limits.
MAX_FLANGE_AGE = 0.25
FLANGE_TOPICS = (
    "/robot/feedback_arm_flange",
    "/dobot_bringup_ros2/msg/FeedInfo",
    "/dobot_bringup_ros2/srv/GetPose",
)
SAMPLE_MODES = (
    "", "stopped", "idle", "free", "free_drive", "cartesian_tracking", "joint_tracking",
    "4", "5", "6",
)


def transform(value):
    T = np.asarray(value, dtype=float)
    if (T.shape != (4, 4) or not np.isfinite(T).all()
            or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-7)
            or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-5)
            or np.linalg.det(T[:3, :3]) < .99999):
        raise ValueError("Pose is not a valid rigid transform")
    return T


def angle(a, b):
    return math.degrees(math.acos(np.clip((np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2, -1, 1)))


def flange_from_status(status, now, max_age=MAX_FLANGE_AGE):
    """Read a millimetre flange pose from the calibration service status payload."""
    flange = status.get("flange") or {}
    if not flange.get("ok"):
        raise ValueError(flange.get("message") or "Waiting for flange feedback")
    if status.get("sequence_active") or status.get("motion_running"):
        raise ValueError("A calibration sequence is running")
    source = flange.get("source") or ""
    if source not in FLANGE_TOPICS and not source.endswith("GetPose"):
        raise ValueError("Current feedback is not a workcell flange pose")
    mode = str(flange.get("mode") or "").strip().lower()
    if mode not in SAMPLE_MODES:
        raise ValueError("The arm is not in a pose that can be sampled")
    stamp = float(flange["received_at"])
    if not 0 <= now - stamp <= max_age:
        raise ValueError("Flange feedback expired")
    T = transform(flange["T_base_flange"]).copy()
    T[:3, 3] *= 1000
    return (source, flange.get("frame") or ""), mode, stamp, T


def stable_pose(rows):
    if len(rows) < 5 or rows[-1][2] - rows[0][2] < .5:
        raise ValueError("Need at least 0.5 s of new flange poses")
    for a, b in zip(rows, rows[1:]):
        if a[:2] != b[:2] or not 0 < b[2] - a[2] <= .32:
            raise ValueError("Mode, feedback source or timestamps changed during sampling")
    poses = [r[3] for r in rows]
    if any(np.linalg.norm(T[:3, 3] - U[:3, 3]) > .35 or angle(T, U) > .12
           for i, T in enumerate(poses) for U in poses[:i]):
        raise ValueError("The flange moved during sampling. Hold the same pivot and retry")
    T = np.mean(poses, axis=0)
    u, _, vt = np.linalg.svd(T[:3, :3])
    T[:3, :3] = u @ vt
    return transform(T)


def distinct(pose, samples):
    if any(angle(pose, s) < 3 for s in samples):
        raise ValueError("Orientation differs from an existing sample by less than 3°. Tilt to a new direction")


def _solve(Ts, keep):
    """Solve R_i t + p_i = c on keep. Report distances for every original row."""
    R, p = Ts[keep, :3, :3], Ts[keep, :3, 3]
    A = (R - R.mean(axis=0)).reshape(-1, 3)
    b = (p.mean(axis=0) - p).reshape(-1)
    offset, _, rank, singular = np.linalg.lstsq(A, b, rcond=None)
    if rank < 3:
        return None
    excitation = float(singular[-1] / math.sqrt(len(keep)))
    points = Ts[:, :3, :3] @ offset + Ts[:, :3, 3]
    pivot = points[keep].mean(axis=0)
    errors = np.linalg.norm(points - pivot, axis=1)
    rms = float(np.sqrt(np.mean(errors[keep] ** 2)))
    worst_index = int(keep[np.argmax(errors[keep])])
    return dict(xyz_mm=offset.tolist(), pivot_mm=pivot.tolist(), errors_mm=errors.tolist(),
                rms_mm=rms, max_mm=float(errors[worst_index]), worst_index=worst_index,
                excitation=excitation, kept_indices=keep.tolist())


def fit(samples, check=None, *, trim=True, rms_limit_mm=DEFAULT_RMS_MM,
        max_limit_mm=DEFAULT_MAX_MM):
    """Iterate worst-residual removal. Validation never affects selection or fitting."""
    if not all(math.isfinite(x) and x > 0 for x in (rms_limit_mm, max_limit_mm)):
        raise ValueError("Error limits must be positive finite numbers")
    n = len(samples)
    if n < 4:
        raise ValueError("Need at least 4 fitting poses")
    Ts = np.stack([transform(s) for s in samples])
    for i, T in enumerate(Ts):
        distinct(T, Ts[:i])
    if check is not None:
        check = transform(check)
        distinct(check, Ts)
    keep = np.arange(n)
    first = _solve(Ts, keep)
    if first is None or first["excitation"] < .08:
        raise ValueError("Orientation coverage is insufficient. Tilt about a second axis")

    best = candidate = first
    removed = []
    excluded = []
    limit = max(0, min(4, n // 3, n - 6)) if trim else 0
    for _ in range(limit):
        if candidate["max_mm"] <= TRIM_STOP_MM:
            break
        idx = candidate["worst_index"]
        removed.append(idx)
        keep = keep[keep != idx]
        candidate = _solve(Ts, keep)
        if candidate is None:
            break
        if candidate["excitation"] < .08 or candidate["rms_mm"] >= best["rms_mm"]:
            continue
        best = candidate
        excluded = removed.copy()

    validation = None
    if check is not None:
        validation = float(np.linalg.norm(check[:3, :3] @ best["xyz_mm"] + check[:3, 3]
                                          - best["pivot_mm"]))
    failures = []
    if not 0 < np.linalg.norm(best["xyz_mm"]) <= 500:
        failures.append("Tool offset is outside the workcell range")
    if best["rms_mm"] > rms_limit_mm:
        failures.append("RMS exceeds the limit")
    if best["max_mm"] > max_limit_mm:
        failures.append(f"Maximum residual exceeds the limit (sample {best['worst_index'] + 1})")
    reason = "; ".join(failures)
    if not failures and validation is not None and validation > CHECK_LIMIT_MM:
        reason = f"Check error exceeds {CHECK_LIMIT_MM:.2f} mm. Recheck the pivot"
    return dict(best, excluded_indices=excluded, raw_rms_mm=first["rms_mm"],
                fit_passed=not failures, rms_limit_mm=rms_limit_mm, max_limit_mm=max_limit_mm,
                raw_max_mm=first["max_mm"], check_mm=validation, reason=reason,
                coverage_blocked=len(removed) > len(excluded) and
                (candidate is None or candidate["excitation"] < .08))


def project(result, xyz, size):
    """Project a flange-frame point through the selected eye-in-hand solution."""
    import cv2
    cam = result["camera_calibration"]
    if tuple(size) != (cam["image_width"], cam["image_height"]):
        raise ValueError("Image resolution does not match the hand-eye result")
    T = transform(result["methods"][result["recommended_method"]]["T_tcp_camera"])
    ray = T[:3, :3].T @ (np.asarray(xyz) - 1000 * T[:3, 3])
    if not np.isfinite(ray).all() or ray[2] <= 0:
        raise ValueError("TCP is behind the camera")
    K = np.asarray(cam["camera_matrix"], float)
    dist = np.asarray(cam.get("dist_coeffs", cam.get("distortion", [])), float).ravel()
    try:
        uv = cv2.projectPoints(ray.reshape(1, 3), np.zeros(3), np.zeros(3), K,
                               dist if dist.size else None)[0].ravel()
    except cv2.error as exc:
        raise ValueError("Camera intrinsics or distortion are invalid") from exc
    if not all(0 <= v < limit for v, limit in zip(uv, size)):
        raise ValueError("TCP projection is outside the image")
    return tuple(map(float, uv))
