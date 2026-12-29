"""2D Image-Based Visual Servoing (IBVS) micro-alignment controller for AnyPlug."""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from .calibration_store import rigid


@dataclass(frozen=True)
class IbvsFeatureSample:
    stamp_s: float
    mode: str
    valid: bool
    current_px: np.ndarray   # (2,)
    target_px: np.ndarray    # (2,)
    error_px: np.ndarray     # (2,) current_px - target_px
    angle_error_deg: float
    approx_depth_m: float
    fx: float
    fy: float
    cx: float
    cy: float
    confidence: float
    detail: str = ""


@dataclass(frozen=True)
class IbvsConfig:
    gain_lambda: float = 2.5
    max_lateral_speed_m_s: float = 0.016
    pixel_tolerance_px: float = 1.0
    hold_s: float = 0.30
    max_age_s: float = 0.25
    min_confidence: float = 0.65
    max_correction_m: float = 0.008
    timeout_s: float = 15.0


def feature_msg_to_sample(msg) -> IbvsFeatureSample:
    stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    return IbvsFeatureSample(
        stamp_s=stamp_s,
        mode=str(msg.mode or "reference_pixel"),
        valid=bool(msg.valid),
        current_px=np.asarray(msg.current_px, dtype=float),
        target_px=np.asarray(msg.target_px, dtype=float),
        error_px=np.asarray(msg.error_px, dtype=float),
        angle_error_deg=float(msg.angle_error_deg),
        approx_depth_m=float(msg.approx_depth_m),
        fx=float(msg.fx),
        fy=float(msg.fy),
        cx=float(msg.cx),
        cy=float(msg.cy),
        confidence=float(msg.confidence),
        detail=str(msg.detail or ""),
    )


class IbvsController:
    """Exact Base-YZ lateral IBVS controller with fixed Base-X and orientation."""

    def __init__(self, cfg: IbvsConfig, start_tool: np.ndarray, T_flange_camera: np.ndarray, started_s: float):
        self.cfg = cfg
        self.start_tool = rigid(start_tool).copy()
        self.command = self.start_tool.copy()
        self.T_flange_camera = rigid(T_flange_camera).copy()
        self.started_s = float(started_s)
        self.aligned_since: float | None = None
        self.last_error_px_norm: float = float("nan")
        self.last_error_mm_est: float = float("nan")

    def compute_base_lateral_velocity(
        self, obs: IbvsFeatureSample, actual_tool: np.ndarray
    ) -> np.ndarray:
        """Compute exact Base [vy, vz] (m/s) that drives pixel error exponentially to zero."""
        if not (obs.fx > 0 and obs.fy > 0 and 0.04 <= obs.approx_depth_m <= 1.5):
            raise ValueError(
                f"Invalid IBVS intrinsics/depth: fx={obs.fx}, fy={obs.fy}, Z={obs.approx_depth_m}"
            )
        if obs.current_px.shape != (2,) or obs.error_px.shape != (2,):
            raise ValueError("Invalid IBVS pixel vector shape")
        if not (np.isfinite(obs.current_px).all() and np.isfinite(obs.error_px).all()):
            raise ValueError("Non-finite IBVS pixel coordinates")

        T_bc = rigid(actual_tool) @ self.T_flange_camera
        R_cb = T_bc[:3, :3].T
        x_n = (float(obs.current_px[0]) - obs.cx) / obs.fx
        y_n = (float(obs.current_px[1]) - obs.cy) / obs.fy
        L_t = (1.0 / obs.approx_depth_m) * np.array(
            [
                [-obs.fx, 0.0, obs.fx * x_n],
                [0.0, -obs.fy, obs.fy * y_n],
            ],
            dtype=float,
        )
        # Pure Base lateral velocity v_b = [0, vy, vz]^T -> v_c = R_cb[:, 1:3] @ [vy, vz]^T
        J_2x2 = L_t @ R_cb[:, 1:3]
        det = float(np.linalg.det(J_2x2))
        if not np.isfinite(det) or abs(det) < 1e-3:
            raise ValueError(f"Ill-conditioned IBVS Jacobian (det={det:.3e})")

        v_yz = -self.cfg.gain_lambda * np.linalg.solve(J_2x2, obs.error_px)
        speed = float(np.linalg.norm(v_yz))
        if speed > self.cfg.max_lateral_speed_m_s:
            v_yz = v_yz * (self.cfg.max_lateral_speed_m_s / speed)
        return v_yz

    def step(
        self, now_s: float, dt: float, actual_tool: np.ndarray, obs: IbvsFeatureSample | None
    ) -> dict:
        if now_s - self.started_s > self.cfg.timeout_s:
            raise ValueError(f"IBVS_TIMEOUT: exceeded {self.cfg.timeout_s:.1f} s")
        if obs is None:
            raise ValueError("IBVS_NO_FEATURE: no IBVS feature observation received")
        age = now_s - obs.stamp_s
        if not np.isfinite(age) or age < -0.05 or age > self.cfg.max_age_s:
            raise ValueError(
                f"IBVS_STALE_FEATURE: age {age * 1000.0:.1f} ms exceeds {self.cfg.max_age_s * 1000.0:.0f} ms"
            )
        if not obs.valid or obs.confidence < self.cfg.min_confidence:
            raise ValueError(
                f"IBVS_INVALID_FEATURE: valid={obs.valid} conf={obs.confidence:.2f} ({obs.detail})"
            )

        err_px = float(np.linalg.norm(obs.error_px))
        self.last_error_px_norm = err_px
        self.last_error_mm_est = err_px * obs.approx_depth_m / max(obs.fx, 1.0) * 1000.0

        v_yz = self.compute_base_lateral_velocity(obs, actual_tool)
        dt_clamped = float(np.clip(dt, 0.005, 0.10))
        next_yz = self.command[1:3, 3] + v_yz * dt_clamped
        delta_yz = next_yz - self.start_tool[1:3, 3]
        if float(np.linalg.norm(delta_yz)) > self.cfg.max_correction_m:
            raise ValueError(
                f"IBVS_LIMIT_EXCEEDED: lateral correction {np.linalg.norm(delta_yz)*1000:.2f} mm "
                f"> {self.cfg.max_correction_m*1000:.1f} mm"
            )

        self.command[:3, :3] = self.start_tool[:3, :3]
        self.command[0, 3] = self.start_tool[0, 3]
        self.command[1:3, 3] = next_yz

        aligned = False
        if err_px <= self.cfg.pixel_tolerance_px:
            if self.aligned_since is None:
                self.aligned_since = now_s
            elif now_s - self.aligned_since >= self.cfg.hold_s:
                aligned = True
        else:
            self.aligned_since = None

        return {
            "stage": "ibvs_fine_align",
            "command": self.command.copy(),
            "error_px_norm": err_px,
            "error_mm_est": self.last_error_mm_est,
            "offset_yz_m": (self.command[1:3, 3] - self.start_tool[1:3, 3]).copy(),
            "v_yz": v_yz,
            "aligned": aligned,
        }
