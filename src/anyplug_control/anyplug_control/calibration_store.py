"""Hand-eye and TCP calibration storage, pivot solver, and target frame resolution."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from typing import Iterable

import numpy as np
from scipy.spatial.transform import Rotation

DEFAULT_CALIBRATION_ROOT = Path.home() / ".ros" / "anyplug" / "calibration"
DEFAULT_TCP_ROOT = Path.home() / ".ros" / "anyplug" / "tcp"
BASE_FRAMES = {"", "base", "base_link", "world", "robot_base"}


def rigid(value) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1.0, atol=1e-4)):
        raise ValueError("Expected a finite right-handed rigid 4x4 transform")
    return matrix


def pose_msg_to_matrix(pose_msg) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, 3] = [float(pose_msg.position.x), float(pose_msg.position.y), float(pose_msg.position.z)]
    q = np.array([
        float(pose_msg.orientation.x),
        float(pose_msg.orientation.y),
        float(pose_msg.orientation.z),
        float(pose_msg.orientation.w),
    ], dtype=float)
    norm = float(np.linalg.norm(q))
    if np.isfinite(norm) and norm > 1e-6:
        T[:3, :3] = Rotation.from_quat(q / norm).as_matrix()
    return T


def matrix_to_pose_dict(T: np.ndarray) -> dict:
    T = rigid(T)
    q = Rotation.from_matrix(T[:3, :3]).as_quat()
    return {
        "position": {"x": float(T[0, 3]), "y": float(T[1, 3]), "z": float(T[2, 3])},
        "orientation": {"x": float(q[0]), "y": float(q[1]), "z": float(q[2]), "w": float(q[3])},
    }


@dataclass(frozen=True)
class StationCalibration:
    handeye_path: Path | None
    handeye_sha256: str
    T_flange_camera: np.ndarray
    camera_optical_frame: str
    tip_in_tool_m: np.ndarray
    robot_tool_reference: str


@dataclass(frozen=True)
class BaseTargetSample:
    stamp_s: float
    target_base: np.ndarray
    target_pose_base: np.ndarray
    source: str
    plane_rms_m: float | None
    consistency_error_m: float | None
    has_velocity: bool
    velocity_base: np.ndarray | None
    detail: str


def solve_tcp_pivot(flange_poses: Iterable[np.ndarray]) -> dict:
    """Solve rigid TCP translation in flange frame from pivot samples.

    For each flange pose (R_i, t_i): R_i * p_tcp - p_world = -t_i.
    """
    poses = [rigid(p) for p in flange_poses]
    if len(poses) < 4:
        raise ValueError("TCP pivot calibration requires at least 4 distinct flange poses")
    rows = []
    rhs = []
    for T in poses:
        rows.append(np.hstack([T[:3, :3], -np.eye(3)]))
        rhs.append(-T[:3, 3])
    A = np.vstack(rows)
    b = np.concatenate(rhs)
    sol, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank < 6:
        raise ValueError("Flange pivot poses lack sufficient rotational diversity (rank < 6)")
    p_tcp = sol[:3]
    p_world = sol[3:]
    residuals = [float(np.linalg.norm(T[:3, :3] @ p_tcp + T[:3, 3] - p_world)) for T in poses]
    rms_m = float(np.sqrt(np.mean(np.square(residuals))))
    return {
        "tip_in_tool_m": p_tcp,
        "tip_in_tool_mm": p_tcp * 1000.0,
        "pivot_world_m": p_world,
        "rms_m": rms_m,
        "max_error_m": float(max(residuals)),
        "sample_count": len(poses),
    }


def find_latest_handeye(root: Path = DEFAULT_CALIBRATION_ROOT) -> Path:
    root = Path(root).expanduser()
    candidates = sorted(root.glob("*/handeye_result.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    for path in candidates:
        try:
            data = json.loads(path.read_text())
            if data.get("acceptance", {}).get("passed") is True:
                return path
        except (OSError, ValueError, TypeError):
            continue
    raise FileNotFoundError(f"No accepted handeye_result.json found under {root}")


def load_handeye(path: Path) -> dict:
    path = Path(path).expanduser().resolve()
    raw = path.read_bytes()
    data = json.loads(raw.decode("utf-8"))
    if data.get("acceptance", {}).get("passed") is not True:
        raise ValueError(f"Hand-eye calibration did not pass acceptance: {path}")
    if data.get("robot_reference_mode") not in (None, "flange"):
        raise ValueError("Hand-eye calibration must use flange reference mode")
    method = data.get("recommended_method")
    methods = data.get("methods", {})
    if method not in methods:
        raise ValueError(f"Recommended hand-eye method {method!r} missing in {path}")
    tf_key = data.get("result_transform", "T_tcp_camera")
    T_flange_camera = rigid(methods[method][tf_key])
    tcp_mount = data.get("tcp_to_flange_mount")
    tip_m = None
    if isinstance(tcp_mount, dict) and "translation_mm_xyz" in tcp_mount:
        tip_m = np.asarray(tcp_mount["translation_mm_xyz"], dtype=float) / 1000.0
        if tip_m.shape != (3,) or not np.isfinite(tip_m).all():
            raise ValueError("Invalid tcp_to_flange_mount in hand-eye file")
    return {
        "path": path,
        "sha256": hashlib.sha256(raw).hexdigest(),
        "T_flange_camera": T_flange_camera,
        "camera_optical_frame": str(data.get("camera_optical_frame", "")),
        "robot_tool_reference": str(data.get("robot_tool_reference", "")),
        "tip_in_tool_m": tip_m,
    }


def save_tcp_to_handeye(handeye_path: Path, tip_mm, *, rms_mm: float | None = None,
                        source: str = "anyplug_control") -> Path:
    path = Path(handeye_path).expanduser().resolve()
    tip = np.asarray(tip_mm, dtype=float)
    if tip.shape != (3,) or not np.isfinite(tip).all():
        raise ValueError("tip_mm must contain 3 finite numbers")
    data = json.loads(path.read_text())
    mount = {
        "parent_frame": "flange",
        "child_frame": "tcp",
        "translation_mm_xyz": [float(tip[0]), float(tip[1]), float(tip[2])],
        "source": source,
    }
    if rms_mm is not None:
        mount["rms_mm"] = float(rms_mm)
    data["tcp_to_flange_mount"] = mount
    path.write_text(json.dumps(data, indent=2) + "\n")
    return path


def save_tcp_profile(name: str, tip_mm, *, handeye_path: Path | None = None,
                     rms_mm: float | None = None, root: Path = DEFAULT_TCP_ROOT) -> Path:
    tip = np.asarray(tip_mm, dtype=float)
    if tip.shape != (3,) or not np.isfinite(tip).all():
        raise ValueError("tip_mm must contain 3 finite numbers")
    root = Path(root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    payload = {
        "name": name,
        "parent_frame": "flange",
        "child_frame": "tcp",
        "translation_mm_xyz": [float(tip[0]), float(tip[1]), float(tip[2])],
    }
    if rms_mm is not None:
        payload["rms_mm"] = float(rms_mm)
    if handeye_path is not None:
        he = load_handeye(handeye_path)
        payload["handeye_path"] = str(he["path"])
        payload["handeye_sha256"] = he["sha256"]
    out = root / f"{name}.json"
    out.write_text(json.dumps(payload, indent=2) + "\n")
    return out


def load_tcp_profile(path: Path, *, expected_handeye_sha256: str | None = None) -> np.ndarray:
    path = Path(path).expanduser().resolve()
    data = json.loads(path.read_text())
    if expected_handeye_sha256 and data.get("handeye_sha256"):
        if data["handeye_sha256"] != expected_handeye_sha256:
            raise ValueError(f"TCP profile {path} does not match the active hand-eye calibration")
    tip = np.asarray(data["translation_mm_xyz"], dtype=float) / 1000.0
    if tip.shape != (3,) or not np.isfinite(tip).all():
        raise ValueError(f"Invalid translation_mm_xyz in {path}")
    return tip


def resolve_station_calibration(handeye_path: Path | None = None,
                                tip_mm=None,
                                tcp_profile: Path | None = None) -> StationCalibration:
    he_path = find_latest_handeye() if handeye_path is None else Path(handeye_path)
    he = load_handeye(he_path)
    tip_m = None
    if tip_mm is not None:
        arr = np.asarray(tip_mm, dtype=float)
        if arr.shape != (3,) or not np.isfinite(arr).all():
            raise ValueError("tip_mm must contain 3 finite values (mm)")
        tip_m = arr / 1000.0
    elif tcp_profile is not None:
        tip_m = load_tcp_profile(tcp_profile, expected_handeye_sha256=he["sha256"])
    elif he["tip_in_tool_m"] is not None:
        tip_m = he["tip_in_tool_m"]
    if tip_m is None:
        raise ValueError("TCP offset required: pass --tip-mm X Y Z, --tcp-profile, or save tcp_to_flange_mount in handeye_result.json")
    return StationCalibration(
        handeye_path=he["path"],
        handeye_sha256=he["sha256"],
        T_flange_camera=he["T_flange_camera"],
        camera_optical_frame=he["camera_optical_frame"],
        tip_in_tool_m=tip_m,
        robot_tool_reference=he["robot_tool_reference"],
    )


def resolve_target_to_base(obs_msg, feedback_buffer, calibration: StationCalibration) -> BaseTargetSample:
    """Resolve a SocketTargetObservation in either base frame or camera optical frame into Base."""
    if not obs_msg.valid:
        raise ValueError(obs_msg.detail or "Invalid target observation")
    stamp_s = float(obs_msg.header.stamp.sec) + float(obs_msg.header.stamp.nanosec) * 1e-9
    frame_id = str(obs_msg.header.frame_id or "").strip()
    T_in = pose_msg_to_matrix(obs_msg.pose)
    vel_in = np.asarray(obs_msg.velocity_m_s, dtype=float) if obs_msg.has_velocity else None

    if frame_id in BASE_FRAMES:
        T_base_target = T_in
        vel_base = vel_in.copy() if (vel_in is not None and np.isfinite(vel_in).all()) else None
    else:
        if calibration.camera_optical_frame and frame_id != calibration.camera_optical_frame:
            raise ValueError(
                f"Observation frame {frame_id!r} does not match calibrated optical frame {calibration.camera_optical_frame!r}"
            )
        T_base_flange = feedback_buffer.interpolate(stamp_s)
        if T_base_flange is None:
            raise ValueError("Cannot interpolate flange pose at observation exposure timestamp")
        T_base_camera = T_base_flange @ calibration.T_flange_camera
        T_base_target = T_base_camera @ T_in
        if vel_in is not None and np.isfinite(vel_in).all():
            vel_base = T_base_camera[:3, :3] @ vel_in
        else:
            vel_base = None

    plane_rms = float(obs_msg.plane_rms_m)
    plane_rms = plane_rms if np.isfinite(plane_rms) else None
    consistency = float(obs_msg.consistency_error_m)
    consistency = consistency if np.isfinite(consistency) else None
    return BaseTargetSample(
        stamp_s=stamp_s,
        target_base=T_base_target[:3, 3].copy(),
        target_pose_base=T_base_target,
        source=str(obs_msg.source or "external_pose"),
        plane_rms_m=plane_rms,
        consistency_error_m=consistency,
        has_velocity=vel_base is not None,
        velocity_base=vel_base,
        detail=str(obs_msg.detail or ""),
    )
