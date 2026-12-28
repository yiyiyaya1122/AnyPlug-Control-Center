"""Pose-sequence planning and state for semi-auto and auto hand–eye sampling."""
from threading import Event, Lock

import numpy as np
from scipy.spatial.transform import Rotation

from .calibration_geometry import transform

SAMPLING_MODES = ("manual", "semi-auto", "auto")
MOUNTINGS = ("eye-in-hand", "eye-to-hand")
SAMPLING_LABELS = {"manual": "Manual", "semi-auto": "Semi-Auto", "auto": "Auto"}
MOUNTING_LABELS = {"eye-in-hand": "Eye in hand", "eye-to-hand": "Eye to hand"}
SEQUENCE_STATES = (
    "idle", "seed_recorded", "poses_ready", "waiting_confirm",
    "moving", "settling", "detecting", "captured", "skipped", "paused",
    "completed",
)
ACTIVE_STATES = ("waiting_confirm", "moving", "settling", "detecting", "captured", "skipped")
DEFAULT_SPANS = {
    "eye-in-hand": {"translation_span_mm": 40.0, "rotation_span_deg": 15.0},
    "eye-to-hand": {"translation_span_mm": 25.0, "rotation_span_deg": 10.0},
}
# Unit offsets in the flange frame: translation scale, then XYZ Euler degrees scale.
OFFSET_LIBRARY = (
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    (0.0, -1.0, 0.0, 0.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    (0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, -1.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
    (0.0, 0.0, 0.0, 0.0, -1.0, 0.0),
    (0.6, 0.0, 0.0, 1.0, 0.0, 0.0),
    (-0.6, 0.0, 0.0, -1.0, 0.0, 0.0),
    (0.0, 0.6, 0.0, 0.0, 1.0, 0.0),
    (0.0, -0.6, 0.0, 0.0, -1.0, 0.0),
    (0.5, 0.5, 0.0, 1.0, 1.0, 0.0),
    (-0.5, -0.5, 0.0, -1.0, -1.0, 0.0),
    (0.0, 0.0, 0.5, 1.0, -1.0, 0.0),
    (0.5, -0.5, 0.3, -1.0, 1.0, 0.0),
    (-0.5, 0.5, -0.3, 1.0, -1.0, 0.4),
    (0.4, 0.0, -0.4, 0.0, 1.0, -0.4),
    (-0.4, 0.0, 0.4, 0.0, -1.0, 0.4),
    (0.0, 0.4, 0.4, -1.0, 0.0, 0.5),
    (0.0, -0.4, -0.4, 1.0, 0.0, -0.5),
    (0.7, 0.3, -0.2, 0.6, -0.8, 0.3),
    (-0.7, -0.3, 0.2, -0.6, 0.8, -0.3),
    (0.3, -0.7, 0.4, -0.8, 0.5, 0.6),
    (-0.3, 0.7, -0.4, 0.8, -0.5, -0.6),
    (0.2, 0.2, 0.8, 0.7, 0.7, -0.4),
    (-0.2, -0.2, -0.8, -0.7, -0.7, 0.4),
    (0.8, -0.2, 0.2, -0.5, 0.9, 0.2),
    (-0.8, 0.2, -0.2, 0.5, -0.9, -0.2),
    (0.0, 0.8, -0.3, 0.9, 0.4, -0.5),
    (0.0, -0.8, 0.3, -0.9, -0.4, 0.5),
    (0.6, 0.6, 0.6, 0.4, -0.6, 0.7),
    (-0.6, -0.6, -0.6, -0.4, 0.6, -0.7),
    (0.5, -0.4, 0.7, -0.7, -0.3, 0.8),
    (-0.5, 0.4, -0.7, 0.7, 0.3, -0.8),
    (0.9, 0.1, -0.5, 0.2, 0.8, -0.6),
    (-0.9, -0.1, 0.5, -0.2, -0.8, 0.6),
)


class SequenceUnavailable(ValueError):
    """Raised when a sequence action is not valid for the current sampling mode."""


def sampling_label(mode):
    return SAMPLING_LABELS.get(mode, mode)


def mounting_label(mode):
    return MOUNTING_LABELS.get(mode, mode)


def default_spans(mounting):
    return dict(DEFAULT_SPANS.get(mounting, DEFAULT_SPANS["eye-in-hand"]))


def matrix_from_pose(pose):
    matrix = np.asarray(pose, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("Seed pose must be a finite 4×4 transform")
    return matrix


def apply_tcp_offset(seed, offset, translation_span_mm, rotation_span_deg):
    translation = np.asarray(offset[:3], dtype=float) * (float(translation_span_mm) / 1000.0)
    rotation = Rotation.from_euler("xyz", np.asarray(offset[3:], dtype=float) * float(rotation_span_deg),
                                   degrees=True).as_matrix()
    return matrix_from_pose(seed) @ transform(rotation, translation)


def format_pose(matrix):
    matrix = matrix_from_pose(matrix)
    xyz = matrix[:3, 3] * 1000.0
    rxyz = Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz", degrees=True)
    return (f"{xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f} mm · "
            f"{rxyz[0]:.1f}, {rxyz[1]:.1f}, {rxyz[2]:.1f}°")


def dobot_pose_mm_deg(matrix):
    matrix = matrix_from_pose(matrix)
    xyz = matrix[:3, 3] * 1000.0
    rxyz = Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz", degrees=True)
    values = (*xyz.tolist(), *rxyz.tolist())
    if any(abs(value) > 360 for value in values[3:]):
        raise ValueError("Planned Dobot orientation is outside ±360°")
    return values


def flexiv_pose_xyzw(matrix):
    matrix = matrix_from_pose(matrix)
    quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return (*matrix[:3, 3].tolist(), *quat.tolist())


def pose_error(current, target):
    current, target = matrix_from_pose(current), matrix_from_pose(target)
    translation = float(np.linalg.norm(current[:3, 3] - target[:3, 3]))
    angle = float(Rotation.from_matrix(current[:3, :3].T @ target[:3, :3]).magnitude())
    return translation, angle


def generate_pose_plan(seed, options, mounting="eye-in-hand"):
    if mounting not in MOUNTINGS:
        raise ValueError(f"Unknown mounting: {mounting}")
    count = int(options.pose_count)
    if count > len(OFFSET_LIBRARY):
        raise ValueError(f"Pose count cannot exceed {len(OFFSET_LIBRARY)}")
    seed = matrix_from_pose(seed)
    poses = []
    for offset in OFFSET_LIBRARY[:count]:
        matrix = apply_tcp_offset(seed, offset, options.translation_span_mm, options.rotation_span_deg)
        poses.append(dict(matrix=matrix.tolist(), pose=format_pose(matrix), state="planned", reason=""))
    return poses


class SequenceOptions:
    def __init__(self, motion_speed=10, pose_count=18, translation_span_mm=40.0,
                 rotation_span_deg=15.0, confirm_each_step=False):
        self.motion_speed = int(motion_speed)
        self.pose_count = int(pose_count)
        self.translation_span_mm = float(translation_span_mm)
        self.rotation_span_deg = float(rotation_span_deg)
        self.confirm_each_step = bool(confirm_each_step)
        if not 1 <= self.motion_speed <= 100:
            raise ValueError("Motion speed must be between 1 and 100")
        if self.pose_count < 15:
            raise ValueError("Pose count must be at least 15")
        if self.translation_span_mm <= 0 or self.rotation_span_deg <= 0:
            raise ValueError("Translation and rotation spans must be positive")

    @classmethod
    def from_mapping(cls, data, mounting="eye-in-hand", sampling_mode="manual"):
        data = data or {}
        spans = default_spans(mounting)
        confirm = data.get("confirm_each_step")
        if confirm is None:
            confirm = sampling_mode == "semi-auto"
        translation = data.get("translation_span_mm")
        rotation = data.get("rotation_span_deg")
        return cls(
            motion_speed=data.get("motion_speed") or 10,
            pose_count=data.get("pose_count") or 18,
            translation_span_mm=spans["translation_span_mm"] if translation is None else translation,
            rotation_span_deg=spans["rotation_span_deg"] if rotation is None else rotation,
            confirm_each_step=confirm,
        )

    def as_dict(self):
        return dict(
            motion_speed=self.motion_speed, pose_count=self.pose_count,
            translation_span_mm=self.translation_span_mm, rotation_span_deg=self.rotation_span_deg,
            confirm_each_step=self.confirm_each_step,
        )


class SequenceStrategy:
    sampling_mode = ""
    mounting = ""

    def label(self):
        return f"{sampling_label(self.sampling_mode)} · {mounting_label(self.mounting)}"

    def generate_poses(self, seed, options):
        if seed is None:
            raise ValueError("Record a seed pose before generating the sequence.")
        return generate_pose_plan(seed, options, self.mounting)

    def confirm(self):
        if self.sampling_mode != "semi-auto":
            raise SequenceUnavailable(f"{self.label()} does not wait for per-pose confirm.")


class EyeInHandSemiAuto(SequenceStrategy):
    """Camera on the robot, board fixed. Operator confirms each planned pose."""
    sampling_mode = "semi-auto"
    mounting = "eye-in-hand"


class EyeToHandSemiAuto(SequenceStrategy):
    """Fixed camera, board on the robot. Operator confirms each planned pose."""
    sampling_mode = "semi-auto"
    mounting = "eye-to-hand"


class EyeInHandAuto(SequenceStrategy):
    """Camera on the robot, board fixed. Sequence runs after the start check."""
    sampling_mode = "auto"
    mounting = "eye-in-hand"


class EyeToHandAuto(SequenceStrategy):
    """Fixed camera, board on the robot. Sequence runs after the start check."""
    sampling_mode = "auto"
    mounting = "eye-to-hand"


STRATEGIES = {
    ("semi-auto", "eye-in-hand"): EyeInHandSemiAuto,
    ("semi-auto", "eye-to-hand"): EyeToHandSemiAuto,
    ("auto", "eye-in-hand"): EyeInHandAuto,
    ("auto", "eye-to-hand"): EyeToHandAuto,
}


def strategy_for(sampling_mode, mounting):
    if sampling_mode not in SAMPLING_MODES:
        raise ValueError(f"Unknown sampling mode: {sampling_mode}")
    if mounting not in MOUNTINGS:
        raise ValueError(f"Unknown mounting: {mounting}")
    if sampling_mode == "manual":
        return None
    return STRATEGIES[(sampling_mode, mounting)]()


class SequenceController:
    def __init__(self, sampling_mode="manual", mounting="eye-in-hand", options=None):
        self.lock = Lock()
        self.confirm_event = Event()
        self.pause_event = Event()
        self.skip_event = Event()
        self.configure(sampling_mode, mounting, options)

    def configure(self, sampling_mode="manual", mounting="eye-in-hand", options=None):
        if sampling_mode not in SAMPLING_MODES:
            raise ValueError(f"Unknown sampling mode: {sampling_mode}")
        if mounting not in MOUNTINGS:
            raise ValueError(f"Unknown mounting: {mounting}")
        self.sampling_mode = sampling_mode
        self.mounting = mounting
        self.options = options if isinstance(options, SequenceOptions) else SequenceOptions.from_mapping(
            options, mounting, sampling_mode)
        if sampling_mode == "auto":
            self.options.confirm_each_step = False
        elif sampling_mode == "semi-auto" and options is None:
            self.options.confirm_each_step = True
        self.strategy = strategy_for(sampling_mode, mounting)
        self.state = "idle"
        self.seed = None
        self.poses = []
        self.pose_index = 0
        self.message = ""
        self.confirm_event.clear()
        self.pause_event.clear()
        self.skip_event.clear()

    def apply_payload(self, payload):
        payload = payload or {}
        sampling_mode = payload.get("sampling_mode", self.sampling_mode)
        mounting = payload.get("calibration_mode", payload.get("mounting", self.mounting))
        with self.lock:
            live = self.state in ACTIVE_STATES or self.state == "paused"
            if live and (sampling_mode != self.sampling_mode or mounting != self.mounting):
                raise ValueError("Pause or finish the current sequence before changing sampling mode or mounting.")
            if live:
                return
        merged = {**self.options.as_dict(), **{key: payload[key] for key in (
            "motion_speed", "pose_count", "translation_span_mm", "rotation_span_deg", "confirm_each_step",
        ) if key in payload}}
        if (sampling_mode != self.sampling_mode or mounting != self.mounting
                or merged != self.options.as_dict()):
            self.configure(sampling_mode, mounting, merged)

    def _require_sequence(self, action):
        if self.strategy is None:
            raise ValueError(f"Manual sampling does not use {action}.")
        return self.strategy

    def needs_confirm(self):
        return self.sampling_mode == "semi-auto" and self.options.confirm_each_step

    def active(self):
        return self.state in ACTIVE_STATES

    def record_seed(self, pose=None):
        self._require_sequence("seed recording")
        if pose is None:
            raise ValueError("Current arm pose is required to record the seed.")
        matrix = matrix_from_pose(pose)
        with self.lock:
            if self.active():
                raise ValueError("Pause the sequence before recording a new seed pose.")
            self.seed = matrix.tolist()
            self.poses = []
            self.pose_index = 0
            self.state = "seed_recorded"
            self.message = f"Seed pose recorded · {format_pose(matrix)}"
            self.confirm_event.clear()
            self.pause_event.clear()
            self.skip_event.clear()
        return self.message

    def generate_poses(self):
        strategy = self._require_sequence("pose generation")
        with self.lock:
            if self.active():
                raise ValueError("Pause the sequence before generating poses.")
            seed = None if self.seed is None else list(self.seed)
            options = self.options
        poses = strategy.generate_poses(seed, options)
        with self.lock:
            self.poses = poses
            self.pose_index = 0
            self.state = "poses_ready"
            self.message = f"Generated {len(poses)} poses around the seed."
        return self.message

    def start(self):
        self._require_sequence("sequence start")
        with self.lock:
            if not self.poses:
                raise ValueError("Generate poses before starting the sequence.")
            if self.state == "completed":
                raise ValueError("The sequence is already complete. Generate poses again to rerun.")
            if self.pose_index >= len(self.poses):
                raise ValueError("No remaining poses in the sequence.")
            if self.state in ACTIVE_STATES:
                raise ValueError("The sequence is already running.")
            self.pause_event.clear()
            self.skip_event.clear()
            self.confirm_event.clear()
            self.state = "waiting_confirm" if self.needs_confirm() else "moving"
            remaining = len(self.poses) - self.pose_index
            self.message = (f"Waiting to confirm pose {self.pose_index + 1} of {len(self.poses)}."
                            if self.needs_confirm() else
                            f"Sequence started · {remaining} poses remaining.")
        return self.message

    def confirm(self):
        strategy = self._require_sequence("pose confirm")
        strategy.confirm()
        with self.lock:
            if not self.needs_confirm():
                raise ValueError("This sequence does not wait for per-pose confirm.")
            if self.state != "waiting_confirm":
                raise ValueError("Confirm next is available only while waiting for a pose.")
            if self.confirm_event.is_set():
                raise ValueError("The current pose is already confirmed.")
            self.confirm_event.set()
            self.message = f"Confirmed pose {self.pose_index + 1} of {len(self.poses)}."
        return self.message

    def pause(self):
        self._require_sequence("sequence pause")
        with self.lock:
            if self.state not in ACTIVE_STATES and self.state != "paused":
                raise ValueError("The sequence is not running.")
            self.pause_event.set()
            self.confirm_event.set()
            self.state = "paused"
            self.message = "Sequence paused."
        return self.message

    def skip(self):
        self._require_sequence("pose skip")
        with self.lock:
            if self.state not in ACTIVE_STATES and self.state != "paused":
                raise ValueError("There is no pose to skip.")
            if self.pose_index >= len(self.poses):
                raise ValueError("There is no pose to skip.")
            if self.state == "paused":
                self._mark_locked("skipped", "Skipped by operator")
                self._advance_locked()
                if self.pose_index >= len(self.poses):
                    self.state = "completed"
                    self.message = "Sequence complete."
                else:
                    self.message = f"Skipped pose. {len(self.poses) - self.pose_index} remaining."
                return self.message
            self.skip_event.set()
            self.confirm_event.set()
            self.message = f"Skipping pose {self.pose_index + 1}."
        return self.message

    def current_pose(self):
        with self.lock:
            if self.pose_index >= len(self.poses):
                return None
            return dict(self.poses[self.pose_index])

    def mark(self, state, reason=""):
        with self.lock:
            self._mark_locked(state, reason)
            self.state = state

    def _mark_locked(self, state, reason=""):
        if 0 <= self.pose_index < len(self.poses):
            self.poses[self.pose_index]["state"] = state
            self.poses[self.pose_index]["reason"] = reason

    def advance(self):
        with self.lock:
            self._advance_locked()
            return self.pose_index >= len(self.poses)

    def _advance_locked(self):
        self.pose_index += 1
        self.confirm_event.clear()
        self.skip_event.clear()

    def finish(self, state, message):
        with self.lock:
            self.state = state
            self.message = message
            self.confirm_event.clear()
            self.skip_event.clear()

    def wait_for_confirm(self, timeout=0.1):
        return self.confirm_event.wait(timeout)

    def pause_requested(self):
        return self.pause_event.is_set()

    def skip_requested(self):
        return self.skip_event.is_set()

    def status(self):
        with self.lock:
            planned = len(self.poses)
            captured = sum(1 for pose in self.poses if pose.get("state") == "captured")
            return dict(
                sampling_mode=self.sampling_mode,
                sampling_mode_label=sampling_label(self.sampling_mode),
                sequence_state=self.state,
                sequence_state_label=self.state.replace("_", " ").capitalize() if self.sampling_mode != "manual" else "",
                sequence_active=self.state in ACTIVE_STATES,
                sequence_message=self.message,
                seed_recorded=self.seed is not None,
                planned_pose_count=planned,
                captured_pose_count=captured,
                pose_index=self.pose_index,
                sequence_ready=self.sampling_mode != "manual",
                **self.options.as_dict(),
                poses=[dict(index=index + 1, state=pose.get("state", "planned"), pose=pose.get("pose", ""),
                            reason=pose.get("reason", ""))
                       for index, pose in enumerate(self.poses)],
            )
