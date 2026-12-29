"""Adapter for external /socket_follow/preview/observation (schema: socket_follow.observation.v2)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Callable

import numpy as np

from .calibration_store import BaseTargetSample, rigid

try:
    import cv2 as _cv2
except Exception:  # pragma: no cover - optional in pure-numpy environments
    _cv2 = None

DEFAULT_SOCKET_VISION_CAL_DIRS = (
    Path("/home/midea/xyzhang/motion_sync/socket_vision/data/calibration"),
)
DEPTH_INVALID_REASONS = {
    "本帧深度无效",
    "深度无效",
    "相机三维中心无效",
    "孔坐标无效",
}


def load_socket_vision_calibration(
    run_id: str,
    method: str | None = None,
    search_dirs: tuple[Path, ...] = DEFAULT_SOCKET_VISION_CAL_DIRS,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    """Load (T_flange_camera, K, D_or_None) for a socket_vision hand-eye run."""
    run_id = str(run_id or "").strip()
    if not run_id:
        raise ValueError("Missing handeye run_id")
    cal_path = None
    for root in search_dirs:
        candidate = Path(root).expanduser() / f"{run_id}.json"
        if candidate.is_file():
            cal_path = candidate
            break
    if cal_path is None:
        raise FileNotFoundError(f"Hand-eye calibration file for run {run_id!r} not found")

    data = json.loads(cal_path.read_text(encoding="utf-8"))
    methods = data.get("methods") or {}
    chosen = method if (method and method in methods) else data.get("recommended_method")
    if not chosen or chosen not in methods:
        raise ValueError(f"Hand-eye method {method!r} missing in {cal_path}")
    tf_key = data.get("result_transform", "T_tcp_camera")
    T_flange_camera = rigid(methods[chosen][tf_key])

    intr = data.get("intrinsics") or {}
    K = np.asarray(intr.get("K"), dtype=float)
    if K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError(f"Invalid camera intrinsics K in {cal_path}")

    rectified = bool(data.get("color_rectified", False)) or bool(
        (data.get("camera_source") or {}).get("rect", False)
    )
    D_raw = intr.get("D")
    D = None
    if not rectified and D_raw is not None:
        D_arr = np.asarray(D_raw, dtype=float).reshape(-1)
        if D_arr.size > 0 and np.isfinite(D_arr).all():
            D = D_arr
    return T_flange_camera, K, D


def project_pixel_to_base_x_plane(
    uv,
    T_base_flange: np.ndarray,
    T_flange_camera: np.ndarray,
    K: np.ndarray,
    D: np.ndarray | None,
    plane_x_m: float,
) -> np.ndarray:
    """Intersect camera ray for pixel (u, v) with the Base-frame plane X = plane_x_m."""
    px = np.asarray(uv, dtype=float)
    if px.shape != (2,) or not np.isfinite(px).all():
        raise ValueError("Invalid pixel coordinates")
    if not np.isfinite(plane_x_m):
        raise ValueError("Invalid plane_x_m")

    if D is not None and _cv2 is not None:
        undist = _cv2.undistortPoints(px.reshape(1, 1, 2), K, D).reshape(2)
        ray_cam = np.array([float(undist[0]), float(undist[1]), 1.0], dtype=float)
    else:
        ray_cam = np.array(
            [(float(px[0]) - K[0, 2]) / K[0, 0], (float(px[1]) - K[1, 2]) / K[1, 1], 1.0],
            dtype=float,
        )

    T_base_cam = rigid(T_base_flange) @ rigid(T_flange_camera)
    origin = T_base_cam[:3, 3]
    direction = T_base_cam[:3, :3] @ ray_cam
    if abs(float(direction[0])) < 0.1:
        raise ValueError("Camera ray nearly parallel to Base-X plane")
    depth_z = (float(plane_x_m) - float(origin[0])) / float(direction[0])
    if not (0.03 <= depth_z <= 2.0):
        raise ValueError(f"Projected camera depth {depth_z:.3f} m out of range [0.03, 2.0]")
    point_base = origin + depth_z * direction
    point_base[0] = float(plane_x_m)
    if not np.isfinite(point_base).all():
        raise ValueError("Non-finite projected base point")
    return point_base


def _extract_target_pixel(data: dict, target_point: str) -> np.ndarray | None:
    if target_point == "center":
        uv = data.get("center_px")
    else:
        holes_px = data.get("holes_px") or {}
        uv = holes_px.get(target_point)
    if uv is None:
        return None
    arr = np.asarray(uv, dtype=float)
    if arr.shape != (2,) or not np.isfinite(arr).all():
        return None
    return arr


def _parse_socket_follow_data(
    data: dict,
    *,
    target_point: str = "P1",
    allow_preview: bool = True,
) -> tuple[int, BaseTargetSample]:
    if data.get("schema") != "socket_follow.observation.v2":
        raise ValueError(f"Unsupported observation schema: {data.get('schema')!r}")

    stamp_text = data.get("stamp_ns_text")
    if stamp_text is None:
        raise ValueError("Missing stamp_ns_text in observation")
    stamp_ns = int(stamp_text)
    stamp_s = float(stamp_ns) * 1e-9

    reason = str(data.get("reason", ""))
    if not data.get("xyz_valid", False):
        raise ValueError(f"Observation xyz_valid=false ({reason or 'no reason'})")

    handeye = data.get("handeye")
    if isinstance(handeye, dict) and handeye.get("matched") is False:
        raise ValueError(f"Hand-eye mismatch in observation ({handeye.get('reason', 'unmatched')})")

    if not allow_preview and not data.get("control_valid", False):
        raise ValueError("Observation control_valid=false")

    if target_point == "center":
        xyz = data.get("center_m")
    else:
        holes = data.get("holes_m") or {}
        xyz = holes.get(target_point)
        if xyz is None:
            raise ValueError(f"Target hole {target_point!r} missing from holes_m")

    target_base = np.asarray(xyz, dtype=float)
    if target_base.shape != (3,) or not np.isfinite(target_base).all():
        raise ValueError(f"Non-finite target coordinates for {target_point!r}")

    T_base_socket = np.eye(4, dtype=float)
    if data.get("pose_valid") and data.get("T_base_socket") is not None:
        T_base_socket = rigid(data["T_base_socket"]).copy()
    T_base_socket[:3, 3] = target_base

    pose_ok = bool(data.get("pose_valid", False))
    ncc = data.get("ncc")
    ncc_ok = ncc is None or (np.isfinite(float(ncc)) and float(ncc) >= 0.45)
    source = "pair_checked" if (pose_ok and ncc_ok) else "external_pose"

    sample = BaseTargetSample(
        stamp_s=stamp_s,
        target_base=target_base,
        target_pose_base=T_base_socket,
        source=source,
        plane_rms_m=None,
        consistency_error_m=None,
        has_velocity=False,
        velocity_base=None,
        detail=reason or "ok",
    )
    return stamp_ns, sample


def parse_socket_follow_observation(
    raw_json: str,
    *,
    target_point: str = "P1",
    allow_preview: bool = True,
) -> tuple[int, BaseTargetSample]:
    """Parse a socket_follow.observation.v2 JSON payload into a BaseTargetSample.

    Returns (stamp_ns, BaseTargetSample). Raises ValueError on invalid or
    unmatched observations so VisionDiagnostics records the exact reason.
    """
    try:
        data = json.loads(raw_json)
    except Exception as exc:
        raise ValueError(f"Malformed observation JSON: {exc}") from exc
    return _parse_socket_follow_data(data, target_point=target_point, allow_preview=allow_preview)


class BaseXPlaneFallback:
    """Short-lived Base-X plane fallback when RGB tracking is strong but depth drops."""

    def __init__(
        self,
        *,
        min_ncc: float = 0.60,
        max_fallback_duration_s: float = 15.0,
        max_step_jump_m: float = 0.015,
        max_total_drift_m: float = 0.250,
        max_calibration_residual_m: float = 0.005,
        search_dirs: tuple[Path, ...] = DEFAULT_SOCKET_VISION_CAL_DIRS,
        calibration_loader: Callable[[str, str | None], tuple[np.ndarray, np.ndarray, np.ndarray | None]] | None = None,
    ):
        self.min_ncc = float(min_ncc)
        self.max_fallback_duration_s = float(max_fallback_duration_s)
        self.max_step_jump_m = float(max_step_jump_m)
        self.max_total_drift_m = float(max_total_drift_m)
        self.max_calibration_residual_m = float(max_calibration_residual_m)
        self.search_dirs = tuple(search_dirs)
        self._loader = calibration_loader
        self._cal_cache: dict[tuple[str, str], tuple[np.ndarray, np.ndarray, np.ndarray | None] | None] = {}
        self.reset()

    def reset(self):
        self.plane_x_m: float | None = None
        self.last_valid_stamp_s: float | None = None
        self.last_valid_target_base: np.ndarray | None = None
        self.last_valid_pose_base: np.ndarray | None = None
        self.last_accepted_target_base: np.ndarray | None = None
        self.handeye_key: str = ""
        self.handeye_run: str = ""
        self.handeye_method: str = ""
        self.verified: bool = False
        self.last_residual_m: float | None = None

    def _get_calibration(self, run_id: str, method: str | None):
        key = (str(run_id or ""), str(method or ""))
        if key in self._cal_cache:
            return self._cal_cache[key]
        try:
            if self._loader is not None:
                cal = self._loader(run_id, method)
            else:
                cal = load_socket_vision_calibration(run_id, method, search_dirs=self.search_dirs)
        except Exception:
            cal = None
        self._cal_cache[key] = cal
        return cal

    def _latch_valid(self, data: dict, sample: BaseTargetSample, target_point: str, feedback_buffer):
        handeye = data.get("handeye") or {}
        run_id = str(handeye.get("run") or "")
        key = str(handeye.get("key") or "")
        method = str(handeye.get("method") or "")
        if run_id != self.handeye_run or key != self.handeye_key:
            self.verified = False
            self.last_residual_m = None
        self.handeye_run = run_id
        self.handeye_key = key
        self.handeye_method = method
        self.plane_x_m = float(sample.target_base[0])
        self.last_valid_stamp_s = float(sample.stamp_s)
        self.last_valid_target_base = sample.target_base.copy()
        self.last_valid_pose_base = sample.target_pose_base.copy()
        self.last_accepted_target_base = sample.target_base.copy()

        if feedback_buffer is None or not run_id:
            return
        uv = _extract_target_pixel(data, target_point)
        if uv is None:
            return
        cal = self._get_calibration(run_id, method)
        if cal is None:
            self.verified = False
            return
        T_base_flange = feedback_buffer.interpolate(sample.stamp_s)
        if T_base_flange is None:
            return
        try:
            T_fc, K, D = cal
            pred = project_pixel_to_base_x_plane(uv, T_base_flange, T_fc, K, D, self.plane_x_m)
            residual = float(np.linalg.norm(pred - sample.target_base))
            self.last_residual_m = residual
            self.verified = residual <= self.max_calibration_residual_m
        except ValueError:
            self.verified = False

    def _try_fallback(self, data: dict, target_point: str, feedback_buffer) -> tuple[int, BaseTargetSample] | None:
        if (
            feedback_buffer is None
            or not self.verified
            or self.plane_x_m is None
            or self.last_valid_stamp_s is None
            or self.last_valid_target_base is None
            or self.last_valid_pose_base is None
            or self.last_accepted_target_base is None
        ):
            return None
        if data.get("schema") != "socket_follow.observation.v2":
            return None
        if data.get("xyz_valid", False) or not data.get("pixel_valid", False):
            return None

        reason = str(data.get("reason") or "")
        if reason not in DEPTH_INVALID_REASONS and "深度" not in reason:
            return None

        handeye = data.get("handeye") or {}
        if (
            handeye.get("matched") is not True
            or str(handeye.get("key") or "") != self.handeye_key
            or str(handeye.get("run") or "") != self.handeye_run
        ):
            return None

        ncc_raw = data.get("ncc")
        if ncc_raw is None:
            return None
        try:
            ncc = float(ncc_raw)
        except (TypeError, ValueError):
            return None
        if not np.isfinite(ncc) or ncc < self.min_ncc:
            return None

        stamp_text = data.get("stamp_ns_text")
        if stamp_text is None:
            return None
        stamp_ns = int(stamp_text)
        stamp_s = float(stamp_ns) * 1e-9
        dt_since_valid = stamp_s - self.last_valid_stamp_s
        if not (0.0 < dt_since_valid <= self.max_fallback_duration_s):
            return None

        uv = _extract_target_pixel(data, target_point)
        if uv is None:
            return None

        cal = self._get_calibration(self.handeye_run, self.handeye_method)
        if cal is None:
            return None
        T_base_flange = feedback_buffer.interpolate(stamp_s)
        if T_base_flange is None:
            return None

        T_fc, K, D = cal
        try:
            point_base = project_pixel_to_base_x_plane(uv, T_base_flange, T_fc, K, D, self.plane_x_m)
        except ValueError:
            return None

        step_jump = float(np.linalg.norm(point_base[1:] - self.last_accepted_target_base[1:]))
        total_drift = float(np.linalg.norm(point_base[1:] - self.last_valid_target_base[1:]))
        if step_jump > self.max_step_jump_m or total_drift > self.max_total_drift_m:
            return None

        self.last_accepted_target_base = point_base.copy()
        T_pose = self.last_valid_pose_base.copy()
        T_pose[:3, 3] = point_base
        sample = BaseTargetSample(
            stamp_s=stamp_s,
            target_base=point_base,
            target_pose_base=T_pose,
            source="rgb_plane_fallback",
            plane_rms_m=None,
            consistency_error_m=None,
            has_velocity=False,
            velocity_base=None,
            detail=f"rgb_plane_fallback (dt={dt_since_valid*1000:.0f}ms, ncc={ncc:.2f})",
        )
        return stamp_ns, sample

    def parse_with_fallback(
        self,
        raw_json: str,
        *,
        target_point: str = "P1",
        allow_preview: bool = True,
        feedback_buffer=None,
        allow_fallback: bool = False,
    ) -> tuple[int, BaseTargetSample, bool]:
        """Parse observation, falling back to latched Base-X plane on short depth drops."""
        try:
            data = json.loads(raw_json)
        except Exception as exc:
            raise ValueError(f"Malformed observation JSON: {exc}") from exc
        try:
            stamp_ns, sample = _parse_socket_follow_data(
                data, target_point=target_point, allow_preview=allow_preview
            )
        except ValueError:
            if allow_fallback:
                fb = self._try_fallback(data, target_point, feedback_buffer)
                if fb is not None:
                    return fb[0], fb[1], True
            raise
        self._latch_valid(data, sample, target_point, feedback_buffer)
        return stamp_ns, sample, False
