#!/usr/bin/env python3
"""Live Berxel depth viewer: click or hover to read depth at a pixel.

Examples:
  ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py
  python3 depth_click_view.py

  python3 depth_click_view.py --topic /camera_berxel/depth/depth_raw --color-topic /camera_berxel/color/color_raw
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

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

DEFAULT_DEPTH_TOPIC = "/camera_berxel/depth/depth_raw"
DEFAULT_COLOR_TOPIC = "/camera_berxel/color/color_raw"

from berxel_depth_util import DEPTH_UNIT_RAW8000, DEPTH_UNIT_RAW16000, DEPTH_UNIT_ROS_MM, depth_image_to_mm
WINDOW_TITLE = "Berxel Depth Inspector"

# BGR theme
C_BG = (34, 36, 42)
C_PANEL = (48, 52, 62)
C_BORDER = (78, 84, 98)
C_ACCENT = (255, 190, 60)
C_ACCENT2 = (255, 130, 90)
C_TEXT = (245, 246, 250)
C_MUTED = (150, 158, 172)
C_OK = (120, 220, 140)
C_BAD = (110, 120, 240)
C_PIN = (255, 220, 80)

TIMES_REGULAR_CANDIDATES = (
    "/usr/share/fonts/truetype/msttcorefonts/Times_New_Roman.ttf",
    "/usr/share/fonts/truetype/msttcorefonts/times.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSerif-Regular.ttf",
    "/usr/share/fonts/opentype/liberation/LiberationSerif-Regular.ttf",
    "C:/Windows/Fonts/times.ttf",
    "C:/Windows/Fonts/Times New Roman.ttf",
)

TIMES_BOLD_CANDIDATES = (
    "/usr/share/fonts/truetype/msttcorefonts/Times_New_Roman_Bold.ttf",
    "/usr/share/fonts/truetype/msttcorefonts/timesbd.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSerif-Bold.ttf",
    "/usr/share/fonts/opentype/liberation/LiberationSerif-Bold.ttf",
    "C:/Windows/Fonts/timesbd.ttf",
    "C:/Windows/Fonts/Times New Roman Bold.ttf",
)


class TimesFont:
    """Render UI text with Times New Roman (Pillow), falling back to Liberation Serif."""

    def __init__(self) -> None:
        from PIL import ImageFont

        self._regular_path = self._find_font(TIMES_REGULAR_CANDIDATES)
        self._bold_path = self._find_font(TIMES_BOLD_CANDIDATES) or self._regular_path
        self._cache: dict[tuple[str, int], "ImageFont.FreeTypeFont"] = {}
        self._warned_fallback = False

    @staticmethod
    def _find_font(candidates: tuple[str, ...]) -> Optional[str]:
        for path in candidates:
            if Path(path).is_file():
                return path
        return None

    def _scale_to_px(self, scale: float) -> int:
        return max(11, int(round(scale * 34)))

    def _get_font(self, scale: float, bold: bool):
        from PIL import ImageFont

        path = self._bold_path if bold else self._regular_path
        if path is None:
            raise RuntimeError(
                "Times New Roman not found. Install fonts: sudo apt install ttf-mscorefonts-installer"
            )
        if "Liberation" in path and not self._warned_fallback:
            print("Note: Times New Roman not installed; using Liberation Serif.", file=sys.stderr)
            self._warned_fallback = True

        size = self._scale_to_px(scale)
        key = (path, size)
        if key not in self._cache:
            self._cache[key] = ImageFont.truetype(path, size=size)
        return self._cache[key]

    def text_size(self, text: str, scale: float = 0.55, bold: bool = False) -> Tuple[int, int]:
        from PIL import ImageDraw, ImageFont

        font = self._get_font(scale, bold)
        bbox = font.getbbox(text)
        return bbox[2] - bbox[0], bbox[3] - bbox[1]

    def draw_text(
        self,
        canvas: np.ndarray,
        text: str,
        org: Tuple[int, int],
        scale: float = 0.55,
        color: Tuple[int, int, int] = C_TEXT,
        weight: int = 1,
    ) -> None:
        from PIL import Image, ImageDraw

        if not text:
            return

        font = self._get_font(scale, bold=weight > 1)
        bbox = font.getbbox(text)
        tw = bbox[2] - bbox[0]
        th = bbox[3] - bbox[1]
        pad = 2 if weight > 1 else 0
        text_img = Image.new("RGBA", (tw + pad * 2, th + pad * 2), (0, 0, 0, 0))
        draw = ImageDraw.Draw(text_img)
        rgb = (color[2], color[1], color[0])

        if weight > 1:
            draw.text((pad + 1, pad + 1), text, font=font, fill=(18, 20, 24, 255))
        draw.text((pad, pad), text, font=font, fill=(*rgb, 255))

        x, y = org
        left = x - bbox[0] + pad
        top = y - bbox[3] + pad
        self._blend_rgba(canvas, text_img, left, top)

    @staticmethod
    def _blend_rgba(canvas: np.ndarray, rgba: "Image.Image", left: int, top: int) -> None:
        h, w = canvas.shape[:2]
        tw, th = rgba.size
        x0, y0 = max(0, left), max(0, top)
        x1, y1 = min(w, left + tw), min(h, top + th)
        if x1 <= x0 or y1 <= y0:
            return

        sx0, sy0 = x0 - left, y0 - top
        sx1, sy1 = sx0 + (x1 - x0), sy0 + (y1 - y0)
        patch = np.array(rgba.crop((sx0, sy0, sx1, sy1)))
        alpha = patch[:, :, 3:4].astype(np.float32) / 255.0
        rgb = patch[:, :, :3].astype(np.float32)
        bgr = rgb[:, :, ::-1]
        roi = canvas[y0:y1, x0:x1].astype(np.float32)
        canvas[y0:y1, x0:x1] = (roi * (1.0 - alpha) + bgr * alpha).astype(np.uint8)


_UI_FONT: Optional[TimesFont] = None


def ui_font() -> TimesFont:
    global _UI_FONT
    if _UI_FONT is None:
        _UI_FONT = TimesFont()
    return _UI_FONT


@dataclass
class DepthRange:
    lo_mm: float
    hi_mm: float


@dataclass
class Layout:
    depth_rect: Tuple[int, int, int, int]  # x, y, w, h in composite image


def color_image_to_bgr(image: Image) -> np.ndarray:
    data = np.frombuffer(image.data, dtype=np.uint8)
    if image.encoding in ("rgb8", "RGB8"):
        rgb = data.reshape(image.height, image.width, 3)
        return rgb[:, :, ::-1].copy()
    if image.encoding in ("bgr8", "BGR8"):
        return data.reshape(image.height, image.width, 3).copy()
    raise ValueError(f"Unsupported color encoding: {image.encoding}")


def depth_to_colormap(
    depth_mm: np.ndarray, min_mm: float, max_mm: float
) -> Tuple[np.ndarray, DepthRange]:
    import cv2

    valid = (depth_mm > min_mm) & (depth_mm < max_mm) & np.isfinite(depth_mm)
    gray = np.zeros(depth_mm.shape, dtype=np.uint8)
    depth_range = DepthRange(lo_mm=min_mm, hi_mm=max_mm)
    if np.any(valid):
        lo = float(np.percentile(depth_mm[valid], 4))
        hi = float(np.percentile(depth_mm[valid], 96))
        hi = max(hi, lo + 1.0)
        depth_range = DepthRange(lo_mm=lo, hi_mm=hi)
        norm = np.clip((depth_mm - lo) / (hi - lo), 0.0, 1.0)
        gray[valid] = (norm[valid] * 255.0).astype(np.uint8)

    color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    color[~valid] = (46, 44, 42)
    return color, depth_range


def sample_depth(depth_mm: np.ndarray, x: int, y: int, min_mm: float, max_mm: float) -> Optional[float]:
    h, w = depth_mm.shape
    if x < 0 or y < 0 or x >= w or y >= h:
        return None
    value = float(depth_mm[y, x])
    if value <= min_mm or value >= max_mm or not np.isfinite(value):
        return None
    return value


def format_depth_long(value: Optional[float]) -> str:
    if value is None:
        return "Invalid / out of range"
    return f"{value:.1f} mm    ({value / 1000.0:.3f} m)"


def alpha_blend_rect(
    canvas: np.ndarray,
    x: int,
    y: int,
    w: int,
    h: int,
    color: Tuple[int, int, int],
    alpha: float,
) -> None:
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(canvas.shape[1], x + w), min(canvas.shape[0], y + h)
    if x1 <= x0 or y1 <= y0:
        return
    roi = canvas[y0:y1, x0:x1].astype(np.float32)
    overlay = np.full_like(roi, color, dtype=np.float32)
    canvas[y0:y1, x0:x1] = (roi * (1.0 - alpha) + overlay * alpha).astype(np.uint8)


def draw_text(
    canvas: np.ndarray,
    text: str,
    org: Tuple[int, int],
    scale: float = 0.55,
    color: Tuple[int, int, int] = C_TEXT,
    thickness: int = 1,
    weight: int = 1,
) -> None:
    del thickness  # Pillow renders anti-aliased glyphs.
    ui_font().draw_text(canvas, text, org, scale=scale, color=color, weight=weight)


def measure_text(text: str, scale: float = 0.55, weight: int = 1) -> Tuple[int, int]:
    return ui_font().text_size(text, scale=scale, bold=weight > 1)


def draw_panel(canvas: np.ndarray, x: int, y: int, w: int, h: int, alpha: float = 0.82) -> None:
    import cv2

    alpha_blend_rect(canvas, x, y, w, h, C_PANEL, alpha)
    cv2.rectangle(canvas, (x, y), (x + w - 1, y + h - 1), C_BORDER, 1, cv2.LINE_AA)


def draw_colorbar(canvas: np.ndarray, x: int, y: int, h: int, depth_range: DepthRange) -> int:
    import cv2

    bar_w = 16
    grad = np.linspace(255, 0, h, dtype=np.uint8).reshape(h, 1)
    grad = np.repeat(grad, bar_w, axis=1)
    bar = cv2.applyColorMap(grad, cv2.COLORMAP_TURBO)
    canvas[y : y + h, x : x + bar_w] = bar
    cv2.rectangle(canvas, (x, y), (x + bar_w - 1, y + h - 1), C_BORDER, 1, cv2.LINE_AA)

    draw_text(canvas, f"{depth_range.hi_mm / 1000:.2f}m", (x + bar_w + 8, y + 16), 0.42, C_MUTED)
    draw_text(canvas, f"{depth_range.lo_mm / 1000:.2f}m", (x + bar_w + 8, y + h - 8), 0.42, C_MUTED)
    draw_text(canvas, "Depth", (x - 2, y - 10), 0.45, C_MUTED)
    return bar_w + 52


def draw_crosshair(canvas: np.ndarray, x: int, y: int) -> None:
    import cv2

    cv2.circle(canvas, (x, y), 12, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(canvas, (x, y), 6, C_ACCENT, 1, cv2.LINE_AA)
    cv2.drawMarker(canvas, (x, y), (255, 255, 255), cv2.MARKER_CROSS, 18, 1, cv2.LINE_AA)
    cv2.drawMarker(canvas, (x, y), C_ACCENT, cv2.MARKER_CROSS, 12, 1, cv2.LINE_AA)


def draw_pin_marker(canvas: np.ndarray, idx: int, px: int, py: int) -> None:
    import cv2

    cv2.circle(canvas, (px, py), 8, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.circle(canvas, (px, py), 5, C_PIN, -1, cv2.LINE_AA)
    draw_text(canvas, str(idx), (px - 5, py + 5), 0.42, (30, 30, 30), 1)


def draw_info_sidebar(
    canvas: np.ndarray,
    x: int,
    y: int,
    w: int,
    h: int,
    cursor: Tuple[int, int],
    hover: Optional[float],
    pins: List[Tuple[int, int, float]],
) -> None:
    draw_panel(canvas, x, y, w, h, alpha=0.95)

    cx, cy = cursor
    inner_x = x + 14
    line_y = y + 28

    draw_text(canvas, "Depth Info", (inner_x, line_y), 0.52, C_ACCENT, 1, weight=2)
    line_y += 34
    draw_text(canvas, "Cursor", (inner_x, line_y), 0.42, C_MUTED)
    line_y += 22
    draw_text(canvas, f"({cx}, {cy})", (inner_x, line_y), 0.55, C_TEXT, 1, weight=2)

    line_y += 34
    draw_text(canvas, "Distance", (inner_x, line_y), 0.42, C_MUTED)
    line_y += 24
    value_color = C_OK if hover is not None else C_BAD
    if hover is None:
        draw_text(canvas, "— invalid —", (inner_x, line_y), 0.52, value_color, 1, weight=2)
    else:
        draw_text(canvas, f"{hover:.1f} mm", (inner_x, line_y), 0.72, value_color, 1, weight=2)
        line_y += 28
        draw_text(canvas, f"{hover / 1000.0:.3f} m", (inner_x, line_y), 0.48, C_MUTED)

    line_y += 36
    draw_text(canvas, f"Pins ({len(pins)})", (inner_x, line_y), 0.42, C_MUTED)
    line_y += 22

    if not pins:
        draw_text(canvas, "Click depth to pin", (inner_x, line_y), 0.42, C_MUTED)
        return

    for idx, (px, py, pd) in enumerate(reversed(pins[-6:]), start=1):
        rank = len(pins) - idx + 1
        draw_text(canvas, f"#{rank}  ({px},{py})", (inner_x, line_y), 0.4, C_TEXT)
        draw_text(canvas, f"{pd:.1f} mm", (inner_x + 120, line_y), 0.4, C_PIN)
        line_y += 20
        if line_y > y + h - 16:
            break


def draw_header(canvas: np.ndarray, title: str, fps: Optional[float] = None) -> None:
    draw_panel(canvas, 0, 0, canvas.shape[1], 46, alpha=0.92)
    draw_text(canvas, title, (18, 30), 0.72, C_TEXT, 1, weight=2)
    if fps is not None and fps > 0:
        draw_text(canvas, f"{fps:.0f} fps", (canvas.shape[1] - 90, 30), 0.48, C_OK)


def draw_footer(canvas: np.ndarray) -> None:
    h, w = canvas.shape[:2]
    draw_panel(canvas, 0, h - 38, w, 38, alpha=0.92)
    hints = [
        ("L-Click", "Pin"),
        ("C", "Clear"),
        ("S", "Save"),
        ("Q", "Quit"),
    ]
    x = 18
    for key, label in hints:
        draw_text(canvas, key, (x, h - 12), 0.45, C_ACCENT)
        kw, _ = measure_text(key, 0.45)
        draw_text(canvas, label, (x + kw + 8, h - 12), 0.45, C_MUTED)
        lw, _ = measure_text(label, 0.45)
        x += kw + lw + 28


def draw_image_frame(canvas: np.ndarray, x: int, y: int, image: np.ndarray, label: str) -> None:
    import cv2

    h, w = image.shape[:2]
    canvas[y : y + h, x : x + w] = image
    cv2.rectangle(canvas, (x - 1, y - 1), (x + w, y + h), C_BORDER, 1, cv2.LINE_AA)
    draw_panel(canvas, x, y - 28, w, 24, alpha=0.9)
    draw_text(canvas, label, (x + 10, y - 10), 0.48, C_TEXT)


def compose_frame(
    depth_mm: np.ndarray,
    color_bgr: Optional[np.ndarray],
    cursor: Tuple[int, int],
    pins: List[Tuple[int, int, float]],
    min_mm: float,
    max_mm: float,
    fps: float = 0.0,
) -> Tuple[np.ndarray, Layout]:
    import cv2

    depth_color, depth_range = depth_to_colormap(depth_mm, min_mm, max_mm)
    img_h, img_w = depth_color.shape[:2]

    pad = 16
    gap = 14
    header_h = 46
    footer_h = 38
    label_h = 28
    sidebar_w = 236
    colorbar_w = 72

    has_color = color_bgr is not None
    images_w = img_w * (2 if has_color else 1) + (gap if has_color else 0) + colorbar_w
    content_h = label_h + img_h
    total_w = pad * 2 + sidebar_w + gap + images_w
    total_h = header_h + pad + content_h + pad + footer_h

    canvas = np.full((total_h, total_w, 3), C_BG, dtype=np.uint8)
    draw_header(canvas, WINDOW_TITLE, fps=fps if fps > 0 else None)

    row_y = header_h + pad
    sidebar_y = row_y
    sidebar_h = content_h
    draw_info_sidebar(
        canvas,
        pad,
        sidebar_y,
        sidebar_w,
        sidebar_h,
        cursor,
        sample_depth(depth_mm, cursor[0], cursor[1], min_mm, max_mm),
        pins,
    )

    depth_x = pad + sidebar_w + gap
    depth_y = row_y + label_h

    depth_vis = depth_color.copy()
    cx, cy = cursor
    if 0 <= cx < img_w and 0 <= cy < img_h:
        draw_crosshair(depth_vis, cx, cy)
    for idx, (px, py, _pd) in enumerate(pins, start=1):
        draw_pin_marker(depth_vis, idx, px, py)

    draw_image_frame(canvas, depth_x, depth_y, depth_vis, "Depth")

    next_x = depth_x + img_w + gap
    if has_color:
        color = color_bgr
        if color.shape[:2] != (img_h, img_w):
            color = cv2.resize(color, (img_w, img_h), interpolation=cv2.INTER_LINEAR)
        draw_image_frame(canvas, next_x, depth_y, color, "RGB")
        next_x += img_w + gap

    draw_colorbar(canvas, next_x, depth_y, img_h, depth_range)
    draw_footer(canvas)

    layout = Layout(depth_rect=(depth_x, depth_y, img_w, img_h))
    return canvas, layout


def compose_waiting_frame(message: str = "Waiting for depth stream…") -> np.ndarray:
    canvas = np.full((480, 860, 3), C_BG, dtype=np.uint8)
    draw_header(canvas, WINDOW_TITLE)
    draw_panel(canvas, 80, 160, 700, 160, alpha=0.85)
    draw_text(canvas, message, (120, 220), 0.75, C_TEXT, 1, weight=2)
    draw_text(canvas, "Launch: ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py", (120, 260), 0.48, C_MUTED)
    draw_footer(canvas)
    return canvas


class DepthClickViewer(Node):
    def __init__(
        self,
        depth_topic: str,
        color_topic: Optional[str],
        min_mm: float,
        max_mm: float,
        depth_unit: str,
    ) -> None:
        super().__init__("berxel_depth_click_view")
        self._depth_unit = depth_unit
        self._min_mm = min_mm
        self._max_mm = max_mm
        self._lock = threading.Lock()
        self._depth_mm: Optional[np.ndarray] = None
        self._color_bgr: Optional[np.ndarray] = None
        self._cursor: Tuple[int, int] = (0, 0)
        self._pins: List[Tuple[int, int, float]] = []
        self._layout: Optional[Layout] = None
        self._fps: float = 0.0
        self._last_frame_t = 0.0

        self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        if color_topic:
            self.create_subscription(Image, color_topic, self._on_color, qos_profile_sensor_data)

    def _on_depth(self, msg: Image) -> None:
        now = time.monotonic()
        if self._last_frame_t > 0:
            dt = now - self._last_frame_t
            if dt > 0:
                inst = 1.0 / dt
                self._fps = inst if self._fps <= 0 else self._fps * 0.85 + inst * 0.15
        self._last_frame_t = now

        depth_mm = depth_image_to_mm(msg, self._depth_unit)
        with self._lock:
            self._depth_mm = depth_mm

    def _on_color(self, msg: Image) -> None:
        try:
            bgr = color_image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return
        with self._lock:
            self._color_bgr = bgr

    def get_snapshot(
        self,
    ) -> Tuple[
        Optional[np.ndarray],
        Optional[np.ndarray],
        Tuple[int, int],
        List[Tuple[int, int, float]],
        float,
    ]:
        with self._lock:
            depth = None if self._depth_mm is None else self._depth_mm.copy()
            color = None if self._color_bgr is None else self._color_bgr.copy()
            cursor = self._cursor
            pins = list(self._pins)
            fps = self._fps
        return depth, color, cursor, pins, fps

    def set_layout(self, layout: Layout) -> None:
        self._layout = layout

    def map_window_point(self, wx: int, wy: int) -> Optional[Tuple[int, int]]:
        if self._layout is None:
            return None
        dx, dy, dw, dh = self._layout.depth_rect
        if wx < dx or wy < dy or wx >= dx + dw or wy >= dy + dh:
            return None
        return wx - dx, wy - dy

    def set_cursor(self, x: int, y: int) -> None:
        self._cursor = (x, y)

    def pin(self, x: int, y: int, depth_mm: float) -> None:
        self._pins.append((x, y, depth_mm))
        if len(self._pins) > 20:
            self._pins.pop(0)

    def clear_pins(self) -> None:
        self._pins.clear()


def on_mouse(event, x, y, _flags, viewer: DepthClickViewer) -> None:
    import cv2

    mapped = viewer.map_window_point(x, y)
    if mapped is None:
        return
    lx, ly = mapped
    viewer.set_cursor(lx, ly)
    if event != cv2.EVENT_LBUTTONDOWN:
        return

    depth, _, _, _, _ = viewer.get_snapshot()
    if depth is None:
        return
    value = sample_depth(depth, lx, ly, viewer._min_mm, viewer._max_mm)
    if value is None:
        print(f"Click ({lx},{ly}): invalid depth")
        return
    viewer.pin(lx, ly, value)
    print(f"Pin #{len(viewer._pins)} at ({lx},{ly}): {format_depth_long(value)}")


def safe_rclpy_shutdown() -> None:
    if rclpy.ok():
        rclpy.shutdown()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Berxel depth click viewer")
    parser.add_argument("--topic", default=DEFAULT_DEPTH_TOPIC, help="Depth image topic")
    parser.add_argument(
        "--color-topic",
        default=DEFAULT_COLOR_TOPIC,
        help="Color image topic (empty string to disable)",
    )
    parser.add_argument(
        "--depth-unit",
        choices=[DEPTH_UNIT_ROS_MM, DEPTH_UNIT_RAW8000, DEPTH_UNIT_RAW16000],
        default=DEPTH_UNIT_ROS_MM,
        help="ros_mm: driver topic value is mm (default); raw8000/raw16000: legacy scale",
    )
    parser.add_argument("--min-mm", type=float, default=50.0)
    parser.add_argument("--max-mm", type=float, default=5000.0)
    return parser


def main() -> int:
    if not os.environ.get("DISPLAY"):
        print("Error: DISPLAY not set. Run on a machine with a desktop session.", file=sys.stderr)
        return 1

    try:
        import cv2
        from PIL import Image  # noqa: F401
    except ImportError:
        print("Error: opencv-python and Pillow required (pip install opencv-python pillow).", file=sys.stderr)
        return 1

    try:
        ui_font()
    except RuntimeError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    args = build_arg_parser().parse_args()
    color_topic = args.color_topic.strip() or None

    rclpy.init()
    viewer = DepthClickViewer(
        depth_topic=args.topic,
        color_topic=color_topic,
        min_mm=args.min_mm,
        max_mm=args.max_mm,
        depth_unit=args.depth_unit,
    )

    cv2.namedWindow(WINDOW_TITLE, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_TITLE, 1180, 620)
    cv2.setMouseCallback(WINDOW_TITLE, on_mouse, viewer)

    print(f"Subscribed: {args.topic}" + (f", {color_topic}" if color_topic else ""))
    print("Move mouse on depth panel; left-click to pin.")

    last_vis: Optional[np.ndarray] = None
    try:
        while rclpy.ok():
            rclpy.spin_once(viewer, timeout_sec=0.01)
            depth, color, cursor, pins, fps = viewer.get_snapshot()

            if depth is None:
                vis = compose_waiting_frame()
                viewer.set_layout(None)
            else:
                vis, layout = compose_frame(
                    depth,
                    color if color_topic else None,
                    cursor,
                    pins,
                    args.min_mm,
                    args.max_mm,
                    fps=fps,
                )
                viewer.set_layout(layout)

            last_vis = vis
            cv2.imshow(WINDOW_TITLE, vis)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("c"):
                viewer.clear_pins()
                print("Cleared pins.")
            if key == ord("s") and last_vis is not None:
                path = "berxel_depth_click.png"
                cv2.imwrite(path, last_vis)
                print(f"Saved {path}")

    finally:
        cv2.destroyAllWindows()
        viewer.destroy_node()
        safe_rclpy_shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
