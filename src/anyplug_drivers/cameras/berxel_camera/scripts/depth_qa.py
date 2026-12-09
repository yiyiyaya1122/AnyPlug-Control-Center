#!/usr/bin/env python3
"""Berxel depth QA: measure depth accuracy and temporal stability from ROS 2 depth topics.

Depth unit (berxel_camera_ros2 /camera_berxel/depth/depth_raw):
  Driver publishes MONO16 after raw>>4; value is depth in millimeters (integer part).
  Default --depth-unit ros_mm. Do NOT multiply by 16/8000 (that doubles the reading).

Examples:
  # Live capture, center ROI, 60 s, compare to 800 mm ground truth
  ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py
  python3 depth_qa.py --duration 60 --ground-truth-mm 800

  # Pick ROI interactively on first frame
  python3 depth_qa.py --interactive --duration 30 --ground-truth-mm 500

  # Fixed ROI, custom output directory
  python3 depth_qa.py --roi 280,180,80,80 --duration 120 -o /tmp/berxel_qa

  # Analyze recorded bag (no camera needed)
  ros2 bag record /camera_berxel/depth/depth_raw -o berxel_depth_test
  python3 depth_qa.py --bag berxel_depth_test --ground-truth-mm 800
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Iterator, Optional, Sequence, Tuple

_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError as exc:
    print("Error: rclpy/sensor_msgs not found. Source ROS 2 setup.bash first.", file=sys.stderr)
    raise SystemExit(1) from exc

from berxel_depth_util import DEPTH_UNIT_RAW8000, DEPTH_UNIT_RAW16000, DEPTH_UNIT_ROS_MM, depth_image_to_mm


DEFAULT_TOPIC = "/camera_berxel/depth/depth_raw"


@dataclass
class Roi:
    x: int
    y: int
    w: int
    h: int

    def clamp(self, width: int, height: int) -> "Roi":
        x = max(0, min(self.x, width - 1))
        y = max(0, min(self.y, height - 1))
        w = max(1, min(self.w, width - x))
        h = max(1, min(self.h, height - y))
        return Roi(x, y, w, h)

    def slice(self) -> Tuple[slice, slice]:
        return slice(self.y, self.y + self.h), slice(self.x, self.x + self.w)


@dataclass
class FrameStats:
    index: int
    stamp_sec: float
    mean_mm: float
    median_mm: float
    std_mm: float
    min_mm: float
    max_mm: float
    valid_pixels: int
    total_pixels: int
    valid_ratio: float


def parse_roi(text: str) -> Roi:
    parts = [int(p.strip()) for p in text.split(",")]
    if len(parts) != 4:
        raise argparse.ArgumentTypeError("ROI must be x,y,width,height")
    return Roi(*parts)


def default_center_roi(width: int, height: int, size: int) -> Roi:
    size = min(size, width, height)
    return Roi((width - size) // 2, (height - size) // 2, size, size)


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def compute_frame_stats(
    depth_mm: np.ndarray,
    roi: Roi,
    frame_index: int,
    stamp_sec: float,
    min_mm: float,
    max_mm: float,
) -> Optional[FrameStats]:
    roi = roi.clamp(depth_mm.shape[1], depth_mm.shape[0])
    ys, xs = roi.slice()
    patch = depth_mm[ys, xs]
    valid = (patch > min_mm) & (patch < max_mm)
    total = patch.size
    valid_count = int(valid.sum())
    if valid_count == 0:
        return None

    values = patch[valid]
    return FrameStats(
        index=frame_index,
        stamp_sec=stamp_sec,
        mean_mm=float(np.mean(values)),
        median_mm=float(np.median(values)),
        std_mm=float(np.std(values)),
        min_mm=float(np.min(values)),
        max_mm=float(np.max(values)),
        valid_pixels=valid_count,
        total_pixels=total,
        valid_ratio=valid_count / total,
    )


def summarize(
    frames: Sequence[FrameStats],
    ground_truth_mm: Optional[float],
    depth_unit: str,
    roi: Roi,
    topic: str,
) -> dict:
    if not frames:
        raise RuntimeError("No valid depth frames collected.")

    means = np.array([f.mean_mm for f in frames], dtype=np.float64)
    stds = np.array([f.std_mm for f in frames], dtype=np.float64)
    valids = np.array([f.valid_ratio for f in frames], dtype=np.float64)
    stamps = np.array([f.stamp_sec for f in frames], dtype=np.float64)
    duration = float(stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
    intervals = np.diff(stamps) if len(stamps) > 1 else np.array([])
    fps = (len(frames) - 1) / duration if duration > 0 else 0.0

    summary = {
        "topic": topic,
        "depth_unit": depth_unit,
        "frame_count": len(frames),
        "duration_sec": duration,
        "fps_estimate": fps,
        "interval_ms_mean": float(np.mean(intervals) * 1000.0) if intervals.size else 0.0,
        "interval_ms_std": float(np.std(intervals) * 1000.0) if intervals.size else 0.0,
        "roi": asdict(roi),
        "valid_ratio_mean": float(np.mean(valids)),
        "valid_ratio_min": float(np.min(valids)),
        "depth_mm_mean_over_frames": float(np.mean(means)),
        "depth_mm_median_over_frames": float(np.median(means)),
        "depth_mm_std_over_frames": float(np.std(means)),
        "depth_mm_peak_to_peak": float(np.max(means) - np.min(means)),
        "spatial_noise_mm_mean": float(np.mean(stds)),
        "spatial_noise_mm_median": float(np.median(stds)),
    }

    if ground_truth_mm is not None:
        err = summary["depth_mm_mean_over_frames"] - ground_truth_mm
        summary["ground_truth_mm"] = ground_truth_mm
        summary["accuracy_error_mm"] = err
        summary["accuracy_abs_error_mm"] = abs(err)
        summary["accuracy_rel_error_pct"] = abs(err) / ground_truth_mm * 100.0

    return summary


def write_frames_csv(path: Path, frames: Sequence[FrameStats]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=list(asdict(frames[0]).keys()),
        )
        writer.writeheader()
        for frame in frames:
            writer.writerow(asdict(frame))


def write_summary_json(path: Path, summary: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def try_plot(output_dir: Path, frames: Sequence[FrameStats], summary: dict) -> Optional[Path]:
    try:
        import matplotlib

        matplotlib.use("Agg")  # headless; avoid Qt conflict after cv2 --interactive
        import matplotlib.pyplot as plt
    except ImportError:
        print("Note: matplotlib not installed; skipping plots.")
        return None
    except Exception as exc:
        print(f"Note: plot skipped ({exc}).")
        return None

    stamps = np.array([f.stamp_sec for f in frames], dtype=np.float64)
    t0 = stamps[0]
    t_rel = stamps - t0
    means = [f.mean_mm for f in frames]
    stds = [f.std_mm for f in frames]

    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

    axes[0].plot(t_rel, means, linewidth=1.0)
    axes[0].set_ylabel("ROI mean depth (mm)")
    axes[0].set_title("Berxel depth QA")
    axes[0].grid(True, alpha=0.3)
    if "ground_truth_mm" in summary:
        axes[0].axhline(summary["ground_truth_mm"], color="r", linestyle="--", label="ground truth")
        axes[0].legend()

    axes[1].plot(t_rel, stds, linewidth=1.0, color="tab:orange")
    axes[1].set_ylabel("ROI spatial std (mm)")
    axes[1].grid(True, alpha=0.3)

    valid_ratio = [f.valid_ratio * 100.0 for f in frames]
    axes[2].plot(t_rel, valid_ratio, linewidth=1.0, color="tab:green")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Valid pixels (%)")
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    plot_path = output_dir / "depth_qa_plot.png"
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)
    return plot_path


def print_summary(summary: dict) -> None:
    print("\n=== Berxel Depth QA Summary ===")
    print(f"Frames: {summary['frame_count']}  Duration: {summary['duration_sec']:.2f} s  "
          f"FPS: {summary['fps_estimate']:.2f}")
    print(f"ROI: x={summary['roi']['x']} y={summary['roi']['y']} "
          f"w={summary['roi']['w']} h={summary['roi']['h']}")
    print(f"Valid ratio: mean={summary['valid_ratio_mean']*100:.1f}%  "
          f"min={summary['valid_ratio_min']*100:.1f}%")
    print(f"Depth mean (temporal avg): {summary['depth_mm_mean_over_frames']:.2f} mm")
    print(f"Temporal stability (std of frame means): {summary['depth_mm_std_over_frames']:.3f} mm")
    print(f"Peak-to-peak (frame means): {summary['depth_mm_peak_to_peak']:.3f} mm")
    print(f"Spatial noise (avg ROI std): {summary['spatial_noise_mm_mean']:.3f} mm")
    if "ground_truth_mm" in summary:
        print(f"Ground truth: {summary['ground_truth_mm']:.1f} mm")
        print(f"Accuracy error: {summary['accuracy_error_mm']:+.2f} mm "
              f"({summary['accuracy_rel_error_pct']:.2f}% abs)")
    print("================================\n")


def safe_rclpy_shutdown() -> None:
    if rclpy.ok():
        rclpy.shutdown()


def select_roi_interactive(depth_mm: np.ndarray) -> Roi:
    if not os.environ.get("DISPLAY"):
        raise RuntimeError(
            "No DISPLAY (headless/SSH session). Use --roi x,y,w,h instead of --interactive."
        )
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("OpenCV required for --interactive (pip install opencv-python).") from exc

    # Prefer matplotlib backend if cv2 Qt plugin fails on some setups.
    cv2.namedWindow("Berxel depth QA - select ROI", cv2.WINDOW_NORMAL)
    vis = depth_mm.copy()
    valid = (vis > 0) & np.isfinite(vis)
    if np.any(valid):
        lo, hi = np.percentile(vis[valid], [5, 95])
        vis = np.clip(vis, lo, hi)
        vis = ((vis - lo) / max(hi - lo, 1e-6) * 255.0).astype(np.uint8)
    else:
        vis = np.zeros_like(depth_mm, dtype=np.uint8)

    vis = cv2.applyColorMap(vis, cv2.COLORMAP_TURBO)
    print("Select ROI with mouse, confirm with ENTER or SPACE.")
    x, y, w, h = cv2.selectROI("Berxel depth QA - select ROI", vis, showCrosshair=True, fromCenter=False)
    cv2.destroyAllWindows()
    cv2.waitKey(1)
    if w <= 0 or h <= 0:
        raise RuntimeError("ROI selection cancelled.")
    return Roi(int(x), int(y), int(w), int(h))


def iter_bag_images(bag_path: Path, topic: str) -> Iterator[Tuple[Image, float]]:
    try:
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
        from rclpy.serialization import deserialize_message
    except ImportError as exc:
        raise RuntimeError("rosbag2_py required for --bag mode.") from exc

    reader = SequentialReader()
    storage_options = StorageOptions(uri=str(bag_path), storage_id="sqlite3")
    converter_options = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)

    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in topics:
        available = ", ".join(sorted(topics))
        raise RuntimeError(f"Topic '{topic}' not in bag. Available: {available}")

    while reader.has_next():
        name, data, _ = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, Image)
        yield msg, stamp_to_sec(msg.header.stamp)


def collect_from_messages(
    messages: Iterable[Tuple[Image, float]],
    roi: Optional[Roi],
    roi_size: int,
    interactive: bool,
    depth_unit: str,
    min_mm: float,
    max_mm: float,
    max_frames: Optional[int],
    duration_sec: Optional[float],
) -> Tuple[list[FrameStats], Roi]:
    frames: list[FrameStats] = []
    chosen_roi: Optional[Roi] = roi
    start_wall = time.monotonic()

    for index, (msg, stamp_sec) in enumerate(messages):
        depth_mm = depth_image_to_mm(msg, depth_unit)

        if chosen_roi is None:
            if interactive:
                chosen_roi = select_roi_interactive(depth_mm)
            else:
                chosen_roi = default_center_roi(msg.width, msg.height, roi_size)
            print(f"Using ROI: {chosen_roi.x},{chosen_roi.y},{chosen_roi.w},{chosen_roi.h}")

        stats = compute_frame_stats(depth_mm, chosen_roi, index, stamp_sec, min_mm, max_mm)
        if stats is not None:
            frames.append(stats)

        if (index + 1) % 30 == 0:
            print(f"  processed {index + 1} frames, kept {len(frames)} valid")

        if max_frames is not None and index + 1 >= max_frames:
            break
        if duration_sec is not None and (time.monotonic() - start_wall) >= duration_sec:
            break

    if chosen_roi is None:
        raise RuntimeError("No depth frames received.")
    return frames, chosen_roi


class DepthQALive(Node):
    def __init__(
        self,
        topic: str,
        duration_sec: float,
        max_frames: Optional[int],
        roi: Optional[Roi],
        roi_size: int,
        interactive: bool,
        depth_unit: str,
        min_mm: float,
        max_mm: float,
    ) -> None:
        super().__init__("berxel_depth_qa")
        self._topic = topic
        self._duration_sec = duration_sec
        self._max_frames = max_frames
        self._roi = roi
        self._roi_size = roi_size
        self._interactive = interactive
        self._depth_unit = depth_unit
        self._min_mm = min_mm
        self._max_mm = max_mm
        self._queue: list[Tuple[Image, float]] = []
        self._done = False
        self._subscription = self.create_subscription(
            Image, topic, self._callback, qos_profile_sensor_data
        )

    def _callback(self, msg: Image) -> None:
        if self._done:
            return
        self._queue.append((msg, stamp_to_sec(msg.header.stamp)))

    def run(self) -> Tuple[list[FrameStats], Roi]:
        print(f"Listening on {self._topic} for {self._duration_sec:.1f} s ...")
        start = time.monotonic()
        while rclpy.ok() and (time.monotonic() - start) < self._duration_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._max_frames is not None and len(self._queue) >= self._max_frames:
                break
        self._done = True

        if not self._queue:
            raise RuntimeError(f"No messages on {self._topic}. Is the camera running?")

        return collect_from_messages(
            iter(self._queue),
            self._roi,
            self._roi_size,
            self._interactive,
            self._depth_unit,
            self._min_mm,
            self._max_mm,
            self._max_frames,
            None,
        )


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Berxel depth accuracy and stability QA")
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help="Depth image topic")
    parser.add_argument("--bag", type=Path, help="Analyze ros2 bag directory instead of live topic")
    parser.add_argument("--duration", type=float, default=60.0, help="Live capture duration (seconds)")
    parser.add_argument("--max-frames", type=int, help="Stop after N frames")
    parser.add_argument("--roi", type=parse_roi, help="ROI as x,y,width,height")
    parser.add_argument("--roi-size", type=int, default=80, help="Center ROI size when --roi not set")
    parser.add_argument("--interactive", action="store_true", help="Select ROI on first frame (needs display)")
    parser.add_argument(
        "--depth-unit",
        choices=[DEPTH_UNIT_ROS_MM, DEPTH_UNIT_RAW8000, DEPTH_UNIT_RAW16000],
        default=DEPTH_UNIT_ROS_MM,
        help="ros_mm: topic pixel is mm (default); raw8000/raw16000: legacy wrong scale",
    )
    parser.add_argument("--ground-truth-mm", type=float, help="Measured distance for accuracy check")
    parser.add_argument("--min-mm", type=float, default=50.0, help="Ignore depth below this (mm)")
    parser.add_argument("--max-mm", type=float, default=5000.0, help="Ignore depth above this (mm)")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("berxel_depth_qa"),
        help="Output directory for CSV/JSON/plot",
    )
    return parser


def main() -> int:
    parser = build_arg_parser()
    args = parser.parse_args()

    if args.bag:
        print(f"Reading bag: {args.bag}")
        messages = iter_bag_images(args.bag, args.topic)
        frames, roi = collect_from_messages(
            messages,
            args.roi,
            args.roi_size,
            args.interactive,
            args.depth_unit,
            args.min_mm,
            args.max_mm,
            args.max_frames,
            None,
        )
    else:
        rclpy.init()
        node = DepthQALive(
            topic=args.topic,
            duration_sec=args.duration,
            max_frames=args.max_frames,
            roi=args.roi,
            roi_size=args.roi_size,
            interactive=args.interactive,
            depth_unit=args.depth_unit,
            min_mm=args.min_mm,
            max_mm=args.max_mm,
        )
        try:
            frames, roi = node.run()
        finally:
            node.destroy_node()
            safe_rclpy_shutdown()

    summary = summarize(
        frames,
        args.ground_truth_mm,
        args.depth_unit,
        roi,
        args.topic,
    )

    output_dir = args.output
    csv_path = output_dir / "depth_qa_frames.csv"
    json_path = output_dir / "depth_qa_summary.json"
    write_frames_csv(csv_path, frames)
    write_summary_json(json_path, summary)
    print_summary(summary)
    print(f"Wrote: {csv_path}")
    print(f"Wrote: {json_path}")

    plot_path = try_plot(output_dir, frames, summary)
    if plot_path:
        print(f"Wrote: {plot_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
