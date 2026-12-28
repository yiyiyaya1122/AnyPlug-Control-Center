"""Loopback HTTP provider for the Control Center hand–eye calibration page."""
import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import signal
from threading import Lock, Thread
from time import monotonic, sleep
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from scipy.spatial.transform import Rotation

from .calibration_geometry import CircleGrid, solve
from .calibration_ros import CalibrationROS, FLEXIV, PULSA
from .calibration_sequence import SAMPLING_MODES, SequenceController, SequenceUnavailable


def bgr_frame(msg):
    formats = {
        "mono8": (1, cv2.COLOR_GRAY2BGR), "rgb8": (3, cv2.COLOR_RGB2BGR),
        "bgr8": (3, None), "rgba8": (4, cv2.COLOR_RGBA2BGR), "bgra8": (4, cv2.COLOR_BGRA2BGR),
    }
    if msg.encoding not in formats:
        raise ValueError(f"Unsupported RGB encoding: {msg.encoding}")
    channels, conversion = formats[msg.encoding]
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * channels or len(msg.data) < msg.step * msg.height:
        raise ValueError("Malformed ROS image data")
    frame = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data,
                       strides=(msg.step, channels, 1))
    return frame if conversion is None else cv2.cvtColor(frame, conversion)


def save_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def result_file(results_dir, run_id):
    if not isinstance(run_id, str) or not run_id or "/" in run_id or "\\" in run_id or run_id in (".", ".."):
        raise ValueError("Invalid calibration run")
    path = (Path(results_dir) / run_id / "handeye_result.json").resolve()
    root = Path(results_dir).resolve()
    if root not in path.parents:
        raise ValueError("Invalid calibration run")
    return path


def camera_calibration_from_samples(samples):
    if not samples:
        raise ValueError("No samples to summarise camera calibration")
    width, height = samples[0]["image_size"]
    matrix = samples[0]["camera_matrix"]
    distortion = samples[0]["distortion"]
    for sample in samples:
        if sample.get("image_size") != [width, height]:
            raise ValueError("Samples use mixed image resolutions")
    return dict(source="camera_info", sample_count=len(samples), image_width=width, image_height=height,
                camera_matrix=matrix, dist_coeffs=distortion)


def acceptance_from_solve(solved):
    method = solved["methods"][solved["recommended_method"]]
    quality = method["validation"]
    finite = all(math.isfinite(quality[key][stat]) for key in quality for stat in ("mean", "max"))
    return dict(passed=bool(finite), failure="" if finite else "Hand-eye residuals are not finite")


def load_result(results_dir, run_id):
    path = result_file(results_dir, run_id)
    if not path.is_file():
        raise ValueError("Calibration result not found")
    data = json.loads(path.read_text())
    if not isinstance(data, dict):
        raise ValueError("Calibration result is invalid")
    return data


def catalog_results(results_dir):
    items = []
    root = Path(results_dir)
    if not root.is_dir():
        return items
    for path in sorted(root.glob("*/handeye_result.json")):
        try:
            data = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        if not isinstance(data, dict) or data.get("calibration_mode") != "eye-in-hand":
            continue
        camera = data.get("camera_calibration") or {}
        width, height = camera.get("image_width"), camera.get("image_height")
        items.append(dict(
            run_id=path.parent.name,
            generated_at=data.get("generated_at") or path.parent.name,
            recommended_method=data.get("recommended_method", ""),
            accepted=bool((data.get("acceptance") or {}).get("passed")),
            robot_reference_mode=data.get("robot_reference_mode", ""),
            has_tcp_to_flange_mount=bool(data.get("tcp_to_flange_mount")),
            image_resolution=f"{width}×{height}" if width and height else "",
        ))
    return items


def attach_mount_to_result(results_dir, run_id, mount):
    if not isinstance(mount, dict):
        raise ValueError("Mount pose is invalid")
    if mount.get("parent_frame") != "flange" or mount.get("child_frame") != "tcp":
        raise ValueError("Only a flange-to-TCP mount can be saved")
    translation = mount.get("translation_mm_xyz")
    orientation = mount.get("orientation_rpy_deg")
    if (not isinstance(translation, list) or len(translation) != 3
            or not isinstance(orientation, list) or len(orientation) != 3):
        raise ValueError("Mount pose needs XYZ translation and Roll/Pitch/Yaw")
    try:
        values = [float(value) for value in (*translation, *orientation)]
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("TCP pose must contain valid numbers") from error
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Mount pose must be finite")
    path = result_file(results_dir, run_id)
    result = load_result(results_dir, run_id)
    if result.get("calibration_mode") != "eye-in-hand":
        raise ValueError("TCP can only be bound to an eye-in-hand result")
    if result.get("robot_reference_mode") != "flange":
        raise ValueError("This result is not referenced to the flange. Recalibrate hand-eye first")
    if not result.get("recommended_method") or not (result.get("acceptance") or {}).get("passed"):
        raise ValueError("The selected result is missing or did not pass acceptance")
    if not result.get("camera_calibration"):
        raise ValueError("The selected result has no camera calibration")
    distance = math.hypot(*values[:3])
    result["tcp_to_flange_mount"] = dict(
        parent_frame="flange", child_frame="tcp",
        translation_mm_xyz=values[:3], translation_distance_mm=distance,
        orientation_rpy_deg=values[3:],
        orientation_convention="extrinsic XYZ, equivalent to Rz(yaw) * Ry(pitch) * Rx(roll)",
    )
    result["mount_updated_at"] = datetime.now().astimezone().isoformat(timespec="seconds")
    save_json(path, result)
    return result


class CalibrationSession:
    def __init__(self, ros, args):
        self.ros = ros
        self.mode = args.calibration_mode
        self.grid = CircleGrid(args.pattern_cols, args.pattern_rows, args.circle_spacing, args.grid_type == "asymmetric")
        self.min_samples = args.min_samples
        self.results_dir = args.results_dir
        self.purpose = getattr(args, "purpose", "handeye")
        self.directory = (args.results_dir if self.purpose == "tcp" else
                          args.results_dir / f"{datetime.now():%Y%m%d-%H%M%S-%f}-{self.mode}-{args.arm_model}")
        self.samples = []
        self.result = None
        self.message = "Detect the board, then capture with the arm stationary."
        self.pattern = "Waiting for board detection"
        self.camera_frame = None
        self.reference = None
        self.command = Lock()
        self.detection_preview = None
        self.sequence_worker = None
        self.sequence = SequenceController(
            getattr(args, "sampling_mode", "manual"), self.mode,
            {key: value for key, value in dict(
                motion_speed=getattr(args, "motion_speed", 10),
                pose_count=getattr(args, "pose_count", 18),
                translation_span_mm=getattr(args, "translation_span_mm", None),
                rotation_span_deg=getattr(args, "rotation_span_deg", None),
                confirm_each_step=getattr(args, "confirm_each_step", None),
            ).items() if value is not None},
        )

    def _frame(self, after=None):
        msg, K, D = self.ros.camera(after)
        return bgr_frame(msg), msg, K, D

    def _detect(self, frame, K, D):
        try:
            target, centers, rms = self.grid.estimate(frame, K, D)
        except (ValueError, cv2.error):
            self.pattern = "Board detection failed"
            self.detection_preview = None
            raise
        self.pattern = f"Grid detected · {rms:.2f} px RMS"
        marked = frame.copy()
        cv2.drawChessboardCorners(marked, (self.grid.cols, self.grid.rows), centers, True)
        preview = marked.copy()
        cv2.putText(preview, "Detected board", (12, 27), cv2.FONT_HERSHEY_SIMPLEX, .65, (100, 235, 255), 2)
        self.detection_preview = (monotonic() + 1.7, preview)
        return target, marked, rms

    def detect(self):
        frame, _, K, D = self._frame()
        self._detect(frame, K, D)
        return self.pattern

    def capture(self):
        first = self.ros.robot()
        frame, msg, K, D = self._frame(after=first.received)
        second = self.ros.robot(after=monotonic())
        if first.source != second.source or first.frame != second.frame:
            raise ValueError("Arm feedback source changed during capture. Hold still and retry.")
        translation = np.linalg.norm(first.matrix[:3, 3] - second.matrix[:3, 3])
        angle = Rotation.from_matrix(first.matrix[:3, :3].T @ second.matrix[:3, :3]).magnitude()
        if translation > 0.001 or angle > np.deg2rad(0.35):
            raise ValueError("The arm moved during capture. Wait for it to settle and retry.")
        if self.camera_frame is not None and msg.header.frame_id != self.camera_frame:
            raise ValueError("Camera optical frame changed. Start a new calibration session.")
        if self.reference is not None and second.frame != self.reference:
            raise ValueError("Arm reference frame changed. Start a new calibration session.")
        target, vis, rms = self._detect(frame, K, D)
        if rms > 0.5:
            raise ValueError(f"Board reprojection RMS {rms:.2f} px exceeds 0.50 px")
        stamp = msg.header.stamp
        if self.samples and self.samples[-1]["image_stamp"] == [stamp.sec, stamp.nanosec]:
            raise ValueError("The last exposure was already captured")
        self.directory.mkdir(parents=True, exist_ok=True)
        index = len(self.samples) + 1
        images = self.directory / "images"
        images.mkdir(exist_ok=True)
        image_file = f"images/{index:03d}.png"
        if not cv2.imwrite(str(self.directory / image_file), vis):
            raise OSError("Could not save board image")
        self.camera_frame = msg.header.frame_id
        self.reference = second.frame
        sample = dict(
            sample_id=index, T_base_tcp=second.matrix.tolist(), T_camera_target=target.tolist(),
            robot_reference_mode="flange", calibration_mode=self.mode,
            robot_pose_source=second.source, reprojection_rms_px=rms, image=image_file,
            image_stamp=[stamp.sec, stamp.nanosec], image_size=[msg.width, msg.height],
            camera_matrix=K.tolist(), distortion=D.tolist(),
        )
        self.samples.append(sample)
        try:
            self.save()
        except OSError:
            self.samples.pop()
            raise
        self.result = None
        return f"Captured sample {index} · {rms:.2f} px RMS"

    def metadata(self):
        pulsa = self.ros.arm_model == PULSA
        return dict(
            run_id=self.directory.name, calibration_mode=self.mode, robot_reference_mode="flange",
            arm_model=self.ros.arm_model, robot_base_frame=self.reference,
            robot_tool_reference="dobot_tool0" if pulsa else "flexiv_feedback_flange",
            camera_optical_frame=self.camera_frame, color_topic=self.ros.color_topic,
            camera_info_topic=self.ros.info_topic, color_rectified=self.ros.rectified,
            grid_type="asymmetric" if self.grid.asymmetric else "symmetric",
            pattern_cols=self.grid.cols, pattern_rows=self.grid.rows,
            circle_spacing_m=self.grid.spacing_m, sampling_mode=self.sequence.sampling_mode,
        )

    def save(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        save_json(self.directory / "samples.json", {**self.metadata(), "samples": self.samples})
        return f"Saved {len(self.samples)} samples to {self.directory}"

    def delete_last(self):
        if not self.samples:
            raise ValueError("No sample to delete")
        sample = self.samples.pop()
        try:
            self.save()
        except OSError:
            self.samples.append(sample)
            raise
        self.result = None
        (self.directory / sample["image"]).unlink(missing_ok=True)
        return "Removed the last sample"

    def calibrate(self):
        if len(self.samples) < self.min_samples:
            raise ValueError(f"Capture at least {self.min_samples} samples first")
        solved = solve(self.samples, self.mode)
        result = {**self.metadata(), "sample_count": len(self.samples),
                  "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                  "camera_calibration": camera_calibration_from_samples(self.samples),
                  "acceptance": acceptance_from_solve(solved), **solved}
        save_json(self.directory / "handeye_result.json", result)
        self.result = result
        return f"Saved {result['result_transform']} to {self.directory / 'handeye_result.json'}"

    def status(self):
        try:
            msg, _, _ = self.ros.camera()
            camera_ok, camera = True, f"{msg.header.frame_id} · {msg.width} × {msg.height}"
        except ValueError as error:
            camera_ok, camera = False, str(error)
        robot_ok, robot = self.ros.robot_status()
        motion_ready, motion = (False, "")
        if hasattr(self.ros, "motion_status"):
            motion_ready, motion = self.ros.motion_status()
        result, matrix = "No calibration result", ""
        if self.result:
            name = self.result["recommended_method"]
            key = self.result["result_transform"]
            method = self.result["methods"][name]
            quality = method["validation"]
            result = (f"{key} · {name} · mean residual {quality['translation_error_mm']['mean']:.2f} mm, "
                      f"{quality['rotation_error_deg']['mean']:.2f}°")
            matrix = np.array2string(np.asarray(method[key]), precision=7)
        samples = list(self.samples)
        sequence = self.sequence.status()
        capture_status = "Hold the arm stationary and capture" if camera_ok and robot_ok else "Waiting for inputs"
        if sequence["sampling_mode"] != "manual":
            capture_status = f"Sequence · {sequence['sequence_state_label'] or 'Idle'}"
        return dict(
            calibration_mode=self.mode,
            calibration_mode_label="Eye in hand" if self.mode == "eye-in-hand" else "Eye to hand",
            camera=camera, camera_ok=camera_ok, robot=robot, robot_ok=robot_ok,
            motion_ready=motion_ready, motion=motion,
            motion_running=bool(sequence.get("sequence_active")),
            flange=self.flange_payload(),
            arm_model=self.ros.arm_model, capture_ready=camera_ok and robot_ok,
            capture_status=capture_status,
            message=self.message, pattern=self.pattern, sample_count=len(samples), min_samples=self.min_samples,
            purpose=self.purpose, save_path=str(self.directory), result=result, result_matrix=matrix,
            samples=[dict(id=s["sample_id"], pattern=f"{s['reprojection_rms_px']:.2f} px",
                          z=f"{s['T_camera_target'][2][3]:.3f} m",
                          robot_position=", ".join(f"{row[3]:.3f}" for row in s["T_base_tcp"][:3]),
                          state=s.get("state", "captured"))
                     for s in samples],
            **sequence,
        )

    def flange_payload(self):
        snapshot = getattr(self.ros, "flange_snapshot", None)
        if callable(snapshot):
            return snapshot()
        try:
            pose = self.ros.robot()
        except (ValueError, AttributeError) as error:
            return dict(ok=False, message=str(error), source="", frame="", mode="",
                        received_at=0.0, T_base_flange=None)
        matrix = getattr(pose, "matrix", None)
        return dict(ok=matrix is not None, message="" if matrix is not None else "Waiting for flange feedback",
                    source=getattr(pose, "source", ""), frame=getattr(pose, "frame", ""),
                    mode=getattr(self.ros, "sample_mode", lambda: "")(),
                    received_at=float(getattr(pose, "received", monotonic())),
                    T_base_flange=None if matrix is None else np.asarray(matrix).tolist())

    def native_jpeg(self):
        frame, _, _, _ = self._frame()
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise ValueError("Could not encode the preview")
        return data.tobytes()

    def _sequence_action(self, name, payload=None):
        if payload:
            self.sequence.apply_payload(payload)
        action = {
            "record_seed": self.record_seed,
            "generate_poses": self.generate_poses,
            "start_sequence": self.start_sequence,
            "confirm_pose": self.confirm_pose,
            "pause_sequence": self.pause_sequence,
            "skip_pose": self.skip_pose,
        }[name]
        return action()

    def record_seed(self):
        pose = self.ros.robot()
        detected = ""
        try:
            detected = self.detect()
        except (ValueError, cv2.error):
            detected = "Board not detected at the seed pose"
        message = self.sequence.record_seed(pose.matrix)
        return f"{message} · {detected}"

    def generate_poses(self):
        return self.sequence.generate_poses()

    def start_sequence(self):
        if hasattr(self.ros, "prepare_motion"):
            self.ros.prepare_motion()
        message = self.sequence.start()
        self._ensure_sequence_worker()
        return message

    def confirm_pose(self):
        message = self.sequence.confirm()
        self._ensure_sequence_worker()
        return message

    def pause_sequence(self):
        message = self.sequence.pause()
        if hasattr(self.ros, "stop_motion"):
            self.ros.stop_motion()
        return message

    def skip_pose(self):
        message = self.sequence.skip()
        if self.sequence.skip_requested() and hasattr(self.ros, "stop_motion"):
            self.ros.stop_motion()
        if self.sequence.status()["sequence_state"] != "paused":
            self._ensure_sequence_worker()
        return message

    def abort(self):
        if self.sequence.sampling_mode != "manual" and self.sequence.active():
            try:
                self.sequence.pause()
            except ValueError:
                pass
        if hasattr(self.ros, "stop_motion"):
            self.ros.stop_motion()
        worker = self.sequence_worker
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)

    def _ensure_sequence_worker(self):
        worker = self.sequence_worker
        if worker is not None and worker.is_alive():
            return
        self.sequence_worker = Thread(target=self._run_sequence, daemon=True)
        self.sequence_worker.start()

    def _interrupted(self):
        return self.sequence.pause_requested() or self.sequence.skip_requested()

    def _run_sequence(self):
        consecutive_misses = 0
        try:
            while True:
                if self.sequence.pause_requested():
                    self.sequence.finish("paused", "Sequence paused.")
                    return
                pose = self.sequence.current_pose()
                if pose is None:
                    captured = self.sequence.status()["captured_pose_count"]
                    self.sequence.finish("completed", f"Sequence complete · {captured} captured poses.")
                    return
                if pose.get("state") == "captured":
                    if self.sequence.advance():
                        captured = self.sequence.status()["captured_pose_count"]
                        self.sequence.finish("completed", f"Sequence complete · {captured} captured poses.")
                        return
                    continue
                if self.sequence.needs_confirm() and self.sequence.status()["sequence_state"] != "moving":
                    self.sequence.finish("waiting_confirm",
                                         f"Waiting to confirm pose {self.sequence.pose_index + 1} of "
                                         f"{len(self.sequence.poses)}.")
                    while not self.sequence.wait_for_confirm(0.1):
                        if self.sequence.pause_requested():
                            self.sequence.finish("paused", "Sequence paused.")
                            return
                    if self.sequence.pause_requested():
                        self.sequence.finish("paused", "Sequence paused.")
                        return
                    if self.sequence.skip_requested():
                        self.sequence.mark("skipped", "Skipped by operator")
                        if self.sequence.advance():
                            captured = self.sequence.status()["captured_pose_count"]
                            self.sequence.finish("completed", f"Sequence complete · {captured} captured poses.")
                            return
                        continue
                try:
                    self.sequence.mark("moving")
                    if hasattr(self.ros, "move_to"):
                        self.ros.move_to(pose["matrix"], self.sequence.options.motion_speed, self._interrupted)
                    if self.sequence.pause_requested():
                        self.sequence.finish("paused", "Sequence paused.")
                        return
                    if self.sequence.skip_requested():
                        raise ValueError("Skipped by operator")
                    self.sequence.mark("settling")
                    sleep(0.2)
                    self.sequence.mark("detecting")
                    captured = self.capture()
                    consecutive_misses = 0
                    self.sequence.mark("captured", captured)
                    self.message = captured
                except (ValueError, OSError, RuntimeError, cv2.error) as error:
                    reason = str(error)
                    if self.sequence.pause_requested():
                        if hasattr(self.ros, "stop_motion"):
                            self.ros.stop_motion()
                        self.sequence.finish("paused", "Sequence paused.")
                        return
                    skipped = self.sequence.skip_requested() or reason in ("Skipped by operator", "Motion stopped")
                    self.sequence.mark("skipped", "Skipped by operator" if skipped else reason)
                    self.message = f"Skipped pose {self.sequence.pose_index + 1}: {reason}"
                    if not skipped:
                        consecutive_misses += 1
                        if consecutive_misses >= 3:
                            if hasattr(self.ros, "stop_motion"):
                                self.ros.stop_motion()
                            self.sequence.finish(
                                "paused",
                                "Sequence paused after three failed poses. Check board visibility, then resume.")
                            return
                    else:
                        consecutive_misses = 0
                if self.sequence.advance():
                    captured = self.sequence.status()["captured_pose_count"]
                    self.sequence.finish("completed", f"Sequence complete · {captured} captured poses.")
                    return
        except Exception as error:
            if hasattr(self.ros, "stop_motion"):
                self.ros.stop_motion()
            self.sequence.finish("paused", f"Sequence paused: {error}")

    def jpeg(self):
        detection = self.detection_preview
        if detection is not None and monotonic() < detection[0]:
            frame = detection[1]
        else:
            frame, _, _, _ = self._frame()
        height, width = frame.shape[:2]
        if width > 960:
            frame = cv2.resize(frame, (960, round(height * 960 / width)), interpolation=cv2.INTER_AREA)
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            raise ValueError("Could not encode the preview")
        return data.tobytes()


class SessionHandler(BaseHTTPRequestHandler):
    def log_message(self, _format, *_args):
        pass

    def send_json(self, value):
        data = json.dumps(value, ensure_ascii=False).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_bytes(self, data, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        session = self.server.session
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        if parsed.path == "/api/status":
            self.send_json(session.status())
        elif parsed.path == "/camera.jpg":
            try:
                self.send_bytes(session.native_jpeg(), "image/jpeg")
            except (ValueError, cv2.error) as error:
                self.send_json({"ok": False, "message": str(error)})
        elif parsed.path == "/api/results":
            self.send_json({"results": catalog_results(session.results_dir)})
        elif parsed.path == "/api/result":
            try:
                self.send_json(load_result(session.results_dir, (query.get("run") or [""])[0]))
            except (ValueError, OSError, json.JSONDecodeError) as error:
                self.send_json({"ok": False, "message": str(error)})
        elif parsed.path == "/video.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while rclpy.ok():
                    try:
                        jpeg = session.jpeg()
                    except (ValueError, cv2.error):
                        sleep(0.15)
                        continue
                    self.wfile.write(f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n".encode())
                    self.wfile.write(jpeg + b"\r\n")
                    sleep(0.14)
            except (BrokenPipeError, ConnectionResetError):
                return
        else:
            self.send_error(404)

    def read_payload(self):
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        if length > 1_000_000:
            raise ValueError("Calibration request is too large")
        raw = self.rfile.read(length)
        if not raw:
            return {}
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError("Calibration request must be a JSON object")
        return data

    def do_POST(self):
        session = self.server.session
        action = {
            "/api/detect": session.detect, "/api/capture": session.capture, "/api/calibrate": session.calibrate,
            "/api/delete_last": session.delete_last, "/api/save": session.save,
        }.get(self.path)
        sequence_action = {
            "/api/record_seed": "record_seed", "/api/generate_poses": "generate_poses",
            "/api/start_sequence": "start_sequence", "/api/confirm_pose": "confirm_pose",
            "/api/pause_sequence": "pause_sequence", "/api/skip_pose": "skip_pose",
        }.get(self.path)
        if self.path == "/api/attach_mount":
            if session.sequence.active():
                self.send_json({"ok": False, "message": "Pause the sequence before saving TCP."})
                return
            try:
                payload = self.read_payload()
                result = attach_mount_to_result(session.results_dir, payload.get("run_id", ""), payload.get("mount"))
                if session.directory.name == result.get("run_id"):
                    session.result = result
                self.send_json({"ok": True, "message": "Saved TCP relative to the flange", "result": result})
            except (ValueError, OSError, json.JSONDecodeError) as error:
                self.send_json({"ok": False, "message": str(error)})
            return
        if session.purpose == "tcp":
            self.send_json({"ok": False, "message": "TCP session is read-only. Record poses on the TCP page."})
            return
        if action is None and sequence_action is None:
            self.send_error(404)
            return
        interrupt = sequence_action in ("pause_sequence", "skip_pose", "confirm_pose")
        if session.sequence.active() and not interrupt:
            self.send_json({"ok": False, "message": "Pause the sequence before using other calibration actions."})
            return
        if not interrupt and not session.command.acquire(blocking=False):
            self.send_json({"ok": False, "message": "A calibration action is already running."})
            return
        try:
            payload = self.read_payload()
            session.message = (session._sequence_action(sequence_action, payload) if sequence_action
                               else action())
            self.send_json({"ok": True, "message": session.message})
        except (ValueError, OSError, RuntimeError, cv2.error, SequenceUnavailable, json.JSONDecodeError) as error:
            session.message = str(error)
            self.send_json({"ok": False, "message": session.message})
        finally:
            if not interrupt:
                session.command.release()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-model", required=True, choices=[FLEXIV, PULSA])
    parser.add_argument("--purpose", choices=["handeye", "tcp"], default="handeye")
    parser.add_argument("--port", type=int, default=8050)
    parser.add_argument("--calibration-mode", choices=["eye-in-hand", "eye-to-hand"], default="eye-in-hand")
    parser.add_argument("--sampling-mode", choices=list(SAMPLING_MODES), default="manual")
    parser.add_argument("--motion-speed", type=int, default=10)
    parser.add_argument("--pose-count", type=int, default=18)
    parser.add_argument("--translation-span-mm", type=float, default=None)
    parser.add_argument("--rotation-span-deg", type=float, default=None)
    parser.add_argument("--confirm-each-step", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--color-topic", default="/cam_0/color/image_rect_raw")
    parser.add_argument("--camera-info-topic", default="/cam_0/color/camera_info")
    parser.add_argument("--image-rectified", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--grid-type", choices=["asymmetric", "symmetric"], default="asymmetric")
    parser.add_argument("--pattern-cols", type=int, default=CircleGrid.cols)
    parser.add_argument("--pattern-rows", type=int, default=CircleGrid.rows)
    parser.add_argument("--circle-spacing", type=float, default=0.020)
    parser.add_argument("--min-samples", type=int, default=15)
    ros_home = Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros")))
    parser.add_argument("--results-dir", type=Path, default=ros_home / "anyplug" / "calibration")
    args = parser.parse_args(argv)
    if (args.min_samples < 3 or min(args.pattern_cols, args.pattern_rows) < 2
            or not np.isfinite(args.circle_spacing) or args.circle_spacing <= 0):
        parser.error("Use at least three samples and a grid with positive dimensions and spacing")
    if not 1 <= args.motion_speed <= 100 or args.pose_count < 15:
        parser.error("Use motion speed 1–100 and at least 15 planned poses")
    for value in (args.translation_span_mm, args.rotation_span_deg):
        if value is not None and (not np.isfinite(value) or value <= 0):
            parser.error("Translation and rotation spans must be positive")
    args.results_dir = args.results_dir.expanduser()
    return args


def main():
    args = parse_args()
    cv2.setNumThreads(2)
    rclpy.init()
    node = None
    server = None
    worker = None
    try:
        try:
            node = CalibrationROS(args.arm_model, args.color_topic, args.camera_info_topic, args.image_rectified,
                                  "anyplug_tcp" if args.purpose == "tcp" else "anyplug_handeye")
        except ImportError as error:
            raise SystemExit(f"Load the ROS workspace for {args.arm_model}: {error}") from error
        server = ThreadingHTTPServer(("127.0.0.1", args.port), SessionHandler)
        server.session = CalibrationSession(node, args)
        worker = Thread(target=server.serve_forever, daemon=True)
        worker.start()

        def request_stop(_signum=None, _frame=None):
            if server.session is not None:
                server.session.abort()
            if rclpy.ok():
                rclpy.shutdown()

        signal.signal(signal.SIGTERM, request_stop)
        signal.signal(signal.SIGINT, request_stop)
        ready = "TCP" if args.purpose == "tcp" else "Calibration"
        print(f"{ready} ready on 127.0.0.1:{args.port} · {args.arm_model} · {server.session.directory}", flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if server is not None:
            if getattr(server, "session", None) is not None:
                server.session.abort()
            if worker is not None:
                server.shutdown()
            server.server_close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
