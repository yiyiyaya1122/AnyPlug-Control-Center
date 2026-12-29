import csv
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt
from PyQt5.QtGui import QColor, QFont, QIcon, QImage, QPainter, QPainterPath, QPen, QPixmap
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDialogButtonBox, QFileDialog, QFrame, QHeaderView, QHBoxLayout, QLabel,
    QLineEdit, QPlainTextEdit, QPushButton, QSizePolicy, QTableWidget, QTableWidgetItem, QTreeView, QVBoxLayout,
    QWidget,
)

AXES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
AXIS_COLORS = ("#4edceb", "#7ee4a7", "#e7bb67", "#93aefb", "#f794b5", "#ff8e72")


def label(text="", name="", wrap=False):
    item = QLabel(text)
    if name:
        item.setObjectName(name)
    item.setTextFormat(Qt.PlainText)
    item.setWordWrap(wrap)
    item.setTextInteractionFlags(Qt.TextSelectableByMouse | Qt.TextSelectableByKeyboard)
    item.setFocusPolicy(Qt.ClickFocus)
    return item


def set_chip(widget, text, tone=""):
    widget.setText(text)
    if widget.property("tone") != tone:
        widget.setProperty("tone", tone)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def status_tone(status):
    return {"Online": "good", "Ready": "good", "Running": "good", "Receiving": "good",
            "Device Manager Conflict": "bad", "Fault": "bad", "Paused": "warn", "Stale": "warn", "External": "warn"}.get(status, "")


def row(*items, spacing=8):
    line = QHBoxLayout()
    line.setContentsMargins(0, 0, 0, 0)
    line.setSpacing(spacing)
    for item in items:
        if item is None:
            line.addStretch()
        elif isinstance(item, QWidget):
            line.addWidget(item)
        else:
            line.addLayout(item)
    return line


def column(*items, spacing=8):
    layout = QVBoxLayout()
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(spacing)
    for item in items:
        if item is None:
            layout.addStretch()
        elif isinstance(item, QWidget):
            layout.addWidget(item)
        else:
            layout.addLayout(item)
    return layout


def dot_icon(color, size=8):
    pixmap = QPixmap(size, size)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    painter.setPen(Qt.NoPen)
    painter.setBrush(QColor(color))
    painter.drawEllipse(1, 1, size - 2, size - 2)
    painter.end()
    return QIcon(pixmap)


def overlay_toggle(title, name, on_color, checked=True):
    """Segmented overlay switch, matching the station monitor toggles."""
    button = QPushButton(title, objectName=name, checkable=True, checked=checked)
    button.setCursor(Qt.PointingHandCursor)
    button.setIconSize(QSize(8, 8))
    button.setFixedHeight(30)
    button.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)

    def sync(*_):
        button.setIcon(dot_icon(on_color if button.isChecked() and button.isEnabled() else "#8b9bb4"))

    button.toggled.connect(sync)
    sync()
    button._sync_dot = sync
    return button


def panel(title, widget=None, extra=None):
    frame = QFrame(objectName="panel")
    layout = column()
    layout.setContentsMargins(11, 9, 11, 10)
    if title:
        layout.addLayout(row(label(title, "section"), None, *([extra] if extra is not None else [])))
    if widget is not None:
        layout.addWidget(widget, 1)
    frame.setLayout(layout)
    return frame


def table(headings):
    view = QTableWidget(0, len(headings))
    view.setHorizontalHeaderLabels(headings)
    view.setEditTriggers(QTableWidget.NoEditTriggers)
    view.setSelectionBehavior(QTableWidget.SelectRows)
    view.verticalHeader().hide()
    view.verticalHeader().setDefaultSectionSize(26)
    view.setShowGrid(False)
    view.setAlternatingRowColors(True)
    view.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    return view


def fill_table(view, rows):
    view.setRowCount(len(rows))
    for i, record in enumerate(rows):
        for j, value in enumerate(record):
            item = view.item(i, j)
            if item is None:
                item = QTableWidgetItem()
                view.setItem(i, j, item)
            item.setText(str(value))


class Events(QWidget):
    def __init__(self, backend, compact=False):
        super().__init__()
        self.backend = backend
        self.compact = compact
        self.view = table(("Time", "Level", "Device", "Module", "Message"))
        header = self.view.horizontalHeader()
        for i in range(4):
            header.setSectionResizeMode(i, QHeaderView.ResizeToContents)
        self.search = QLineEdit(placeholderText="Search events")
        self.level = QComboBox()
        self.level.addItems(["All levels", "INFO", "WARNING", "ERROR", "DEBUG"])
        self.auto = QCheckBox("Auto-scroll", checked=True)
        self.pause = QCheckBox("Freeze")
        export = QPushButton("Export CSV")
        export.clicked.connect(self.export)
        self.setLayout(column(row(self.level, self.search, None, self.auto, self.pause, export), self.view))
        self.search.textChanged.connect(self.refresh)
        self.level.currentIndexChanged.connect(self.refresh)
        self.pause.toggled.connect(self.refresh)
        self.backend.event_added.connect(self.refresh)
        self.refresh()

    def filtered(self):
        needle = self.search.text().lower()
        severity = self.level.currentText()
        return [entry for entry in self.backend.events if (severity == "All levels" or entry[1] == severity)
                and needle in " ".join(entry).lower()]

    def refresh(self, *_):
        if self.pause.isChecked():
            return
        rows = self.filtered()
        fill_table(self.view, rows[-45:] if self.compact else rows)
        if self.auto.isChecked():
            self.view.scrollToBottom()

    def export(self):
        path = choose_save_file(self, "Export event log", "anyplug-events.csv", "CSV (*.csv)")
        if path:
            try:
                with Path(path).open("w", newline="", encoding="utf-8") as file:
                    writer = csv.writer(file)
                    writer.writerow(["time", "level", "device", "module", "message"])
                    writer.writerows(self.filtered())
            except OSError as error:
                alert(self, "Export failed", str(error))


class WrenchPlot(QWidget):
    def __init__(self, torque=False, compact=False):
        super().__init__()
        self.torque = torque
        self.samples = ()
        self.axes = {3, 4, 5} if torque else {0, 1, 2}
        self.setMinimumHeight(98 if compact else 142)

    def set_samples(self, samples):
        self.samples = tuple(samples)
        if self.isVisible():
            self.update()

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        r = QRectF(36, 12, max(1, self.width()-51), max(1, self.height()-35))
        painter.fillRect(self.rect(), QColor("#101922"))
        painter.setFont(QFont("DejaVu Sans Mono", 8))
        if not self.samples or not self.axes:
            painter.setPen(QColor("#9aabbb"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Wrench data unavailable")
            return
        samples = self.samples
        end = samples[-1][0]
        axes = sorted(self.axes)
        values = [sample[axis] for _, sample in samples for axis in axes]
        bound = max(.25 if self.torque else 2., max(abs(num) for num in values)*1.1)
        for i in range(5):
            y = r.top() + i*r.height()/4
            x = r.left() + i*r.width()/4
            painter.setPen(QColor("#273946"))
            painter.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
            painter.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()))
            painter.setPen(QColor("#9aabbb"))
            painter.drawText(QPointF(3, y+3), f"{bound*(1-i/2):.1f}")
        painter.drawText(QPointF(r.left(), r.bottom()+15), "−12 s")
        painter.drawText(QPointF(r.right()-13, r.bottom()+15), "0 s")
        axis_span = max(.1, end - 12)
        for axis in axes:
            path = QPainterPath()
            started = False
            for timestamp, sample in samples:
                if timestamp < end-12:
                    continue
                x = r.right() + (timestamp-end)/12*r.width()
                y = r.center().y() - sample[axis]/bound*r.height()/2
                if not started:
                    path.moveTo(x, y)
                    started = True
                else:
                    path.lineTo(x, y)
            painter.setPen(QPen(QColor(AXIS_COLORS[axis]), 1.7))
            painter.drawPath(path)


CENTER_COLOR = QColor("#22d3ee")
PROBE_COLOR = QColor("#ff3b30")
POINTFIELD_UINT8 = 2
POINTFIELD_UINT32 = 6
POINTFIELD_FLOAT32 = 7


def image_view_rect(widget_size, image_size):
    """Letterbox an image inside the widget, matching CameraPreview paint."""
    width, height = widget_size.width(), widget_size.height()
    size = QSize(image_size.width(), image_size.height())
    size.scale(widget_size, Qt.KeepAspectRatio)
    return QRectF((width-size.width())/2, (height-size.height())/2, size.width(), size.height())


def widget_to_image(rect, image_size, pos):
    """Map a widget point onto an image pixel, or None outside the letterboxed frame."""
    if rect is None or image_size.width() < 1 or image_size.height() < 1:
        return None
    point = pos if isinstance(pos, QPointF) else QPointF(pos)
    if not rect.contains(point):
        return None
    pos = point
    nw, nh = image_size.width(), image_size.height()
    x = int(((pos.x()-rect.x()) / max(rect.width()-1, 1)) * max(nw-1, 1))
    y = int(((pos.y()-rect.y()) / max(rect.height()-1, 1)) * max(nh-1, 1))
    return max(0, min(nw-1, x)), max(0, min(nh-1, y))


def image_to_widget(rect, image_size, x, y):
    nw, nh = max(image_size.width()-1, 1), max(image_size.height()-1, 1)
    return QPointF(rect.x() + (x / nw) * max(rect.width()-1, 1),
                   rect.y() + (y / nh) * max(rect.height()-1, 1))


def sample_rgb(image, x, y):
    if image is None or image.isNull():
        return None
    color = image.pixelColor(int(x), int(y))
    if image.format() in (QImage.Format_Grayscale8, QImage.Format_Indexed8):
        return {"gray": color.red()}
    return {"r": color.red(), "g": color.green(), "b": color.blue()}


def _depth_pixels(message):
    import numpy as np

    encoding = message.encoding.lower()
    width, height, stride = message.width, message.height, message.step
    data = bytes(message.data)
    if encoding not in ("16uc1", "mono16", "32fc1") or not width or not height or not stride:
        return None, None
    order = ">" if message.is_bigendian else "<"
    dtype = np.dtype(order + ("f4" if encoding == "32fc1" else "u2"))
    if stride < width*dtype.itemsize or len(data) < height*stride:
        return None, None
    pixels = np.ndarray((height, width), dtype=dtype, buffer=data, strides=(stride, dtype.itemsize))
    return pixels, encoding


def sample_depth(message, x, y):
    """Read a depth pixel as millimetres (integer encodings) or metres (32FC1)."""
    pixels, encoding = _depth_pixels(message)
    if pixels is None:
        return None
    height, width = pixels.shape
    x, y = max(0, min(int(x), width-1)), max(0, min(int(y), height-1))
    value = pixels[y, x]
    if encoding == "32fc1":
        metres = float(value)
        if not (metres == metres) or metres <= 0:
            return {"depth": None, "unit": "m"}
        return {"depth": metres, "unit": "m"}
    millimetres = int(value)
    if millimetres <= 0:
        return {"depth": None, "unit": "mm"}
    return {"depth": millimetres, "unit": "mm"}


def _cloud_field(message, name):
    import numpy as np

    field = next((item for item in message.fields if item.name == name), None)
    if field is None:
        return None
    count = int(message.width) * max(int(message.height), 1)
    if count < 1 or message.point_step < 1:
        return None
    data = bytes(message.data)
    if len(data) < count * message.point_step:
        return None
    order = ">" if message.is_bigendian else "<"
    if field.datatype == POINTFIELD_FLOAT32:
        dtype = np.dtype(order + "f4")
    elif field.datatype == POINTFIELD_UINT32:
        dtype = np.dtype(order + "u4")
    elif field.datatype == POINTFIELD_UINT8:
        dtype = np.dtype("u1")
    else:
        return None
    raw = np.frombuffer(data, dtype=np.uint8, count=count * message.point_step)
    packed = raw.reshape(count, message.point_step)[:, field.offset:field.offset+dtype.itemsize]
    return np.frombuffer(packed.tobytes(), dtype=dtype)


def decode_point_cloud(message):
    """Decode XYZ and optional RGB from a PointCloud2 payload."""
    import numpy as np

    xs, ys, zs = _cloud_field(message, "x"), _cloud_field(message, "y"), _cloud_field(message, "z")
    if xs is None or ys is None or zs is None:
        return None
    width, height = int(message.width), int(message.height)
    organized = height > 1
    xyz = np.column_stack((xs, ys, zs)).astype(np.float32, copy=False)
    rgb = None
    packed = _cloud_field(message, "rgb")
    if packed is None:
        packed = _cloud_field(message, "rgba")
    if packed is not None:
        bits = packed.view(np.uint32) if packed.dtype.kind == "f" else packed.astype(np.uint32, copy=False)
        rgb = np.column_stack(((bits >> 16) & 255, (bits >> 8) & 255, bits & 255)).astype(np.uint8)
    else:
        channels = [_cloud_field(message, name) for name in ("r", "g", "b")]
        if all(channel is not None for channel in channels):
            rgb = np.column_stack(channels).astype(np.uint8)
    return {"width": width, "height": height, "organized": organized, "xyz": xyz, "rgb": rgb, "pick": None}


def _colorize_depth(z):
    import numpy as np

    output = np.zeros(z.shape + (3,), dtype=np.uint8)
    valid = np.isfinite(z) & (z > 0)
    if valid.any():
        scale = np.clip(1. - z[valid]/2., 0.05, 1.)
        gray = (12 + 243*scale).astype(np.uint8)
        output[valid] = gray[:, None]
    return output


def render_point_cloud(message):
    """Turn a PointCloud2 frame into a 2D preview and a per-pixel pick map."""
    import numpy as np

    cloud = decode_point_cloud(message)
    if cloud is None:
        return QImage(), None
    xyz, rgb = cloud["xyz"], cloud["rgb"]
    if cloud["organized"]:
        height, width = cloud["height"], cloud["width"]
        z = xyz[:, 2].reshape(height, width)
        if rgb is not None:
            pixels = rgb.reshape(height, width, 3).copy()
            invalid = ~(np.isfinite(z) & (z > 0))
            pixels[invalid] = 0
        else:
            pixels = _colorize_depth(z)
        image = QImage(pixels.tobytes(), width, height, 3*width, QImage.Format_RGB888).copy()
        return image, cloud
    valid = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 1e-6)
    width, height = 640, 480
    pixels = np.zeros((height, width, 3), dtype=np.uint8)
    pick = np.full((height, width), -1, dtype=np.int32)
    if valid.any():
        points = xyz[valid]
        index = np.flatnonzero(valid)
        u = points[:, 0] / points[:, 2]
        v = points[:, 1] / points[:, 2]
        umin, umax = float(u.min()), float(u.max())
        vmin, vmax = float(v.min()), float(v.max())
        uspan, vspan = max(umax-umin, 1e-6), max(vmax-vmin, 1e-6)
        px = np.clip(((u-umin)/uspan*(width-1)).astype(np.int32), 0, width-1)
        py = np.clip(((v-vmin)/vspan*(height-1)).astype(np.int32), 0, height-1)
        order = np.argsort(-points[:, 2])
        colors = rgb[valid][order] if rgb is not None else _colorize_depth(points[order, 2])
        pixels[py[order], px[order]] = colors
        pick[py[order], px[order]] = index[order]
    cloud["pick"] = pick
    image = QImage(pixels.tobytes(), width, height, 3*width, QImage.Format_RGB888).copy()
    return image, cloud


def sample_point_cloud(cloud, x, y):
    if not cloud:
        return None
    xyz, rgb = cloud["xyz"], cloud["rgb"]
    if cloud["organized"]:
        width, height = cloud["width"], cloud["height"]
        x, y = max(0, min(int(x), width-1)), max(0, min(int(y), height-1))
        index = y * width + x
    else:
        pick = cloud.get("pick")
        if pick is None:
            return None
        height, width = pick.shape
        x, y = max(0, min(int(x), width-1)), max(0, min(int(y), height-1))
        index = int(pick[y, x])
        if index < 0:
            return {"x": x, "y": y, "xyz": None, "rgb": None}
    point = xyz[index]
    valid = bool(np_finite_point(point))
    color = None if rgb is None else tuple(int(v) for v in rgb[index])
    return {"x": int(x), "y": int(y), "xyz": tuple(float(v) for v in point) if valid else None, "rgb": color}


def np_finite_point(point):
    return all(value == value and abs(value) < 1e6 for value in point) and float(point[2]) > 0


def frame_snapshot(message, stream, image=None):
    """Collect display metadata from an Image, CompressedImage or PointCloud2 frame."""
    info = {
        "resolution": "—", "encoding": "—", "frame": "—",
        "layout": "—", "points": "—", "fields": "—",
    }
    if message is None:
        return info
    header = getattr(message, "header", None)
    if header is not None:
        info["frame"] = str(getattr(header, "frame_id", "") or "—")
    if hasattr(message, "format"):
        info["encoding"] = str(message.format or "compressed")
        info["layout"] = "Compressed image"
        if image is not None and not image.isNull():
            info["resolution"] = f"{image.width()} × {image.height()}"
        return info
    if stream == "Point cloud" or hasattr(message, "fields"):
        width, height = int(getattr(message, "width", 0) or 0), int(getattr(message, "height", 0) or 0)
        count = width * max(height, 1)
        info["encoding"] = "PointCloud2"
        info["layout"] = "Organized" if height > 1 else "Unorganized"
        info["resolution"] = f"{width} × {height}" if height > 1 else (f"{count} points" if count else "—")
        info["points"] = str(count) if count else "—"
        names = [str(field.name) for field in getattr(message, "fields", ()) if getattr(field, "name", "")]
        info["fields"] = ", ".join(names) if names else "—"
        return info
    width, height = int(getattr(message, "width", 0) or 0), int(getattr(message, "height", 0) or 0)
    if width and height:
        info["resolution"] = f"{width} × {height}"
    info["encoding"] = str(getattr(message, "encoding", "") or "—")
    info["layout"] = "Raw image"
    return info


def probe_lines(stream, sample):
    """HUD text for the current probe sample."""
    if not sample:
        return ("x=—  y=—", "—")
    first = f"x={sample['x']}  y={sample['y']}"
    if stream == "Depth":
        depth, unit = sample.get("depth"), sample.get("unit", "mm")
        if depth is None:
            return (first, "depth=—")
        if unit == "m":
            return (first, f"depth={depth:.3f} m")
        return (first, f"depth={int(depth)} mm")
    if stream == "Point cloud":
        xyz = sample.get("xyz")
        second = "X=—  Y=—  Z=—" if not xyz else f"X={xyz[0]:.3f}  Y={xyz[1]:.3f}  Z={xyz[2]:.3f}"
        color = sample.get("rgb")
        if color:
            return (first, second, f"r={color[0]}  g={color[1]}  b={color[2]}")
        return (first, second)
    if "gray" in sample:
        return (first, f"gray={sample['gray']}")
    return (first, f"r={sample.get('r', '—')}  g={sample.get('g', '—')}  b={sample.get('b', '—')}")


class CameraPreview(QWidget):
    """Show the selected ROS camera stream."""
    def __init__(self, inspect=False):
        super().__init__()
        self.setMinimumSize(250, 170)
        self.device = None
        self.stream = "RGB"
        self.overlay = True
        self.inspect = inspect
        self.show_center = True
        self.show_probe = True
        self._last_frame = None
        self._image = None
        self._cloud = None
        self._hover = None
        self.live = False
        self.on_inspect = None
        if inspect:
            self.setMouseTracking(True)

    def present_live(self, device, stream, frame):
        self.live = True
        self.device, self.stream = device, stream
        if frame is not self._last_frame:
            self._last_frame = frame
            self._cloud = None
            if frame is None:
                self._image = None
            elif stream == "Point cloud":
                self._image, self._cloud = render_point_cloud(frame)
            else:
                self._image = ros_image(frame, stream)
        if self.isVisible():
            self.update()

    def present(self, device, stream):
        self.live = False
        self.device, self.stream = device, stream
        self._last_frame = None
        self._image = None
        self._cloud = None
        self._hover = None
        if self.isVisible():
            self.update()

    def view_rect(self):
        if self._image is None or self._image.isNull():
            return None
        return image_view_rect(self.size(), self._image.size())

    def hover_pixel(self, pos):
        if self._image is None or self._image.isNull():
            return None
        mapped = widget_to_image(self.view_rect(), self._image.size(), pos)
        if mapped is None:
            return None
        return mapped

    def probe_sample(self, x, y):
        sample = {"x": int(x), "y": int(y)}
        if self.stream == "Depth":
            sample.update(sample_depth(self._last_frame, x, y) or {"depth": None, "unit": "mm"})
            return sample
        if self.stream == "Point cloud":
            picked = sample_point_cloud(self._cloud, x, y) or {}
            sample.update(picked)
            sample["x"], sample["y"] = int(x), int(y)
            return sample
        color = sample_rgb(self._image, x, y) or {}
        sample.update(color)
        return sample

    def mouseMoveEvent(self, event):
        if self.inspect and self.show_probe and self.live:
            pixel = self.hover_pixel(event.pos())
            self._hover = None if pixel is None else self.probe_sample(*pixel)
            self.setCursor(Qt.CrossCursor if self.show_probe else Qt.ArrowCursor)
            self.update()
            if callable(self.on_inspect):
                self.on_inspect()
        super().mouseMoveEvent(event)

    def leaveEvent(self, event):
        if self._hover is not None:
            self._hover = None
            self.update()
            if callable(self.on_inspect):
                self.on_inspect()
        super().leaveEvent(event)

    def _draw_cross(self, painter, rect, point, color, dashed):
        painter.save()
        pen = QPen(color, 1)
        if dashed:
            pen.setStyle(Qt.DashLine)
        painter.setPen(pen)
        painter.drawLine(QPointF(rect.left(), point.y()), QPointF(rect.right(), point.y()))
        painter.drawLine(QPointF(point.x(), rect.top()), QPointF(point.x(), rect.bottom()))
        painter.drawRect(QRectF(point.x()-2, point.y()-2, 4, 4))
        painter.restore()

    def _draw_stream_badge(self, painter, rect):
        role = getattr(self.device, "role", "camera")
        text = f"{role} · {self.stream}"
        font = QFont("DejaVu Sans", 8)
        font.setWeight(QFont.DemiBold)
        painter.setFont(font)
        width = painter.fontMetrics().horizontalAdvance(text) + 12
        box = QRectF(rect.x() + 6, rect.y() + 6, width, 16)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(8, 12, 18, 150))
        painter.drawRoundedRect(box, 7, 7)
        painter.setPen(QColor("#c5d4e0"))
        painter.drawText(box, Qt.AlignCenter, text)

    def _draw_inspect(self, painter, rect):
        if not self.inspect:
            return
        if self.show_center and self.stream == "RGB" and self._image is not None:
            cx, cy = self._image.width() // 2, self._image.height() // 2
            self._draw_cross(painter, rect, image_to_widget(rect, self._image.size(), cx, cy), CENTER_COLOR, False)
        if self.show_probe and self._hover is not None:
            point = image_to_widget(rect, self._image.size(), self._hover["x"], self._hover["y"])
            self._draw_cross(painter, rect, point, PROBE_COLOR, True)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#101922"))
        if self.live:
            painter.setPen(QColor("#9aabbb"))
            if self._image is None or self._image.isNull():
                painter.drawText(self.rect(), Qt.AlignCenter, "Waiting for supported ROS image frames")
            else:
                rect = self.view_rect()
                painter.drawImage(rect, self._image)
                self._draw_inspect(painter, rect)
                self._draw_stream_badge(painter, rect)
            return
        painter.setPen(QColor("#9aabbb"))
        painter.drawText(self.rect(), Qt.AlignCenter, "No camera frames")


class ToolPreview(QWidget):
    """Schematic of the selected tool state."""
    def __init__(self):
        super().__init__()
        self.kind, self.value, self.rotation = "", None, None
        self.setMinimumHeight(174)

    def update_tool(self, kind, value, rotation=None):
        self.kind, self.value, self.rotation = kind, value, rotation
        if self.isVisible():
            self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        try:
            self.draw_tool(painter)
        finally:
            painter.end()

    def draw_tool(self, painter):
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#101922"))
        painter.setPen(QColor("#9aabbb"))
        if self.value is None or not self.kind:
            painter.drawText(self.rect(), Qt.AlignCenter, "Tool diagram unavailable")
            return

        center = self.rect().center()
        scale = max(.5, min(self.width()/280, self.height()/235))
        painter.translate(center)
        painter.scale(scale, scale)
        painter.setPen(QPen(QColor("#334755"), 1))
        painter.drawLine(QPointF(-96, 74), QPointF(96, 74))
        painter.setPen(QPen(QColor("#94b6c8"), 1.4))
        painter.setBrush(QColor("#354b5b"))
        painter.drawRoundedRect(QRectF(-31, -71, 62, 18), 4, 4)
        painter.setBrush(QColor("#243f50"))
        painter.drawRoundedRect(QRectF(-64, -54, 128, 62), 8, 8)
        painter.setBrush(QColor("#406275"))
        painter.drawRoundedRect(QRectF(-52, -2, 104, 13), 4, 4)
        painter.setFont(QFont("DejaVu Sans Mono", 9))
        painter.setPen(QColor("#9aabbb"))
        painter.drawText(QRectF(-108, -92, 216, 16), Qt.AlignCenter, self.kind.upper())
        painter.setPen(QPen(QColor("#7fe4ee"), 1.6))
        if self.kind == "vacuum":
            painter.setBrush(QColor("#2a5264") if self.value else QColor("#425665"))
            painter.drawRoundedRect(QRectF(-12, 10, 24, 25), 3, 3)
            painter.drawRoundedRect(QRectF(-46, 34, 92, 26), 11, 11)
        else:
            if self.rotation is not None:
                painter.save()
                painter.translate(0, 8)
                painter.rotate(-float(self.rotation))
                painter.translate(0, -8)
            gap = 30.0 - self.value*19
            for sign in (-1, 1):
                painter.save()
                painter.scale(sign, 1)
                painter.setBrush(QColor("#698494"))
                jaw = QPainterPath(QPointF(gap, 11))
                for point in ((gap+13, 11), (gap+13, 60), (gap-7, 60), (gap-7, 51), (gap, 51)):
                    jaw.lineTo(*point)
                jaw.closeSubpath()
                painter.drawPath(jaw)
                painter.restore()
            if self.rotation is not None:
                painter.setPen(QPen(QColor("#7fe4ee"), 1.8))
                painter.drawLine(QPointF(0, 8), QPointF(0, 28))
                painter.setBrush(QColor("#7fe4ee"))
                marker = QPainterPath(QPointF(0, 34))
                marker.lineTo(4.5, 26)
                marker.lineTo(-4.5, 26)
                marker.closeSubpath()
                painter.drawPath(marker)
                painter.restore()
                painter.setPen(QPen(QColor("#7fe4ee"), 1.5))
                painter.setBrush(QColor("#1b303c"))
                painter.drawEllipse(QPointF(0, 8), 11, 11)
        caption = "TOOL STATE" if self.rotation is None else f"{float(self.rotation):.0f}°"
        painter.setPen(QColor("#9aabbb"))
        painter.drawText(QRectF(-108, 80, 216, 18), Qt.AlignCenter, caption)


def ros_image(message, stream):
    """Decode sensor_msgs images without requiring cv_bridge or a camera SDK."""
    from PyQt5.QtGui import QImage
    import numpy as np

    if hasattr(message, "format"):
        return QImage.fromData(bytes(message.data))
    encoding = message.encoding.lower()
    width, height, stride = message.width, message.height, message.step
    data = bytes(message.data)
    if not width or not height or not stride or len(data) < height*stride:
        return QImage()
    if encoding in ("16uc1", "mono16", "32fc1") and stream == "Depth":
        order = ">" if message.is_bigendian else "<"
        dtype = np.dtype(order + ("f4" if encoding == "32fc1" else "u2"))
        if stride < width*dtype.itemsize:
            return QImage()
        pixels = np.ndarray((height, width), dtype=dtype, buffer=data, strides=(stride, dtype.itemsize))
        # Fixed display scale keeps a distance visually stable between frames.
        pixels = pixels if encoding == "32fc1" else pixels.astype(np.float32)/1000.
        valid = np.isfinite(pixels) & (pixels > 0)
        output = np.zeros((height, width), dtype=np.uint8)
        output[valid] = np.clip(255 * (1. - pixels[valid]/2.), 12, 255).astype(np.uint8)
        return QImage(output.tobytes(), width, height, width, QImage.Format_Grayscale8).copy()
    formats = {
        "rgb8": (3, QImage.Format_RGB888), "bgr8": (3, QImage.Format_BGR888),
        "rgba8": (4, QImage.Format_RGBA8888), "bgra8": (4, QImage.Format_RGBA8888),
        "mono8": (1, QImage.Format_Grayscale8), "8uc1": (1, QImage.Format_Grayscale8),
    }
    channels, image_format = formats.get(encoding, (0, None))
    if not channels or stride < width*channels:
        return QImage()
    image = QImage(data, width, height, stride, image_format).copy()
    return image.rgbSwapped() if encoding == "bgra8" else image


def dialog_button(title, callback, primary=False):
    button = QPushButton(title, objectName="primary" if primary else "")
    button.setCursor(Qt.PointingHandCursor)
    button.clicked.connect(callback)
    return button


class CardDialog(QDialog):
    def __init__(self, parent, title, chip="", chip_tone="", width=368):
        super().__init__(parent)
        self.setObjectName("cardDialog")
        self.setWindowTitle(title)
        self.setModal(True)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setAttribute(Qt.WA_TranslucentBackground, True)
        self._drag = None
        heading = label(title, "section")
        if chip:
            badge = label(chip, "chip")
            set_chip(badge, chip, chip_tone)
            header = row(heading, None, badge)
        else:
            header = row(heading, None)
        self.body = column(header, spacing=8)
        self.card = QFrame(objectName="dialogCard")
        self.card.setLayout(self.body)
        self.body.setContentsMargins(18, 16, 18, 16)
        self.setLayout(column(self.card))
        self.setFixedWidth(width)

    def add_widget(self, widget):
        self.body.addWidget(widget)

    def add_layout(self, layout):
        self.body.addLayout(layout)

    def set_buttons(self, primary, secondary=None, default_secondary=True):
        yes = dialog_button(primary[0], primary[1], True)
        if secondary is None:
            buttons = row(yes, None)
        else:
            no = dialog_button(secondary[0], secondary[1])
            if default_secondary:
                no.setDefault(True)
                no.setAutoDefault(True)
            else:
                yes.setDefault(True)
                yes.setAutoDefault(True)
            buttons = row(yes, no)
            buttons.setStretch(0, 1)
            buttons.setStretch(1, 1)
        self.add_layout(buttons)
        return yes

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._drag = event.globalPos() - self.frameGeometry().topLeft()
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._drag is not None and event.buttons() & Qt.LeftButton:
            self.move(event.globalPos() - self._drag)
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        self._drag = None
        super().mouseReleaseEvent(event)


def confirm(parent, title, message, yes="Yes", no="No", chip="Warning", tone="warn"):
    dialog = CardDialog(parent, title, chip, tone, 400)
    dialog.add_widget(label(message, "muted", wrap=True))
    dialog.set_buttons((yes, dialog.accept), (no, dialog.reject))
    return dialog.exec_() == QDialog.Accepted


def alert(parent, title, message, chip="Error", tone="bad"):
    dialog = CardDialog(parent, title, chip, tone, 400)
    dialog.add_widget(label(message, "muted", wrap=True))
    dialog.set_buttons(("OK", dialog.accept))
    dialog.exec_()


def show_detail(parent, title, message, detail=""):
    dialog = CardDialog(parent, title, width=520)
    dialog.add_widget(label(message, "muted", wrap=True))
    if detail:
        view = QPlainTextEdit(detail)
        view.setReadOnly(True)
        view.setMinimumHeight(220)
        dialog.add_widget(view)
    dialog.set_buttons(("Close", dialog.accept))
    dialog.exec_()


class FileCardDialog(CardDialog):
    def __init__(self, parent, title, start, filters, save=False):
        super().__init__(parent, title, width=760)
        self.picker = QFileDialog(self.card, title, start, filters)
        self.picker.setOption(QFileDialog.DontUseNativeDialog, True)
        self.picker.setWindowFlags(Qt.Widget)
        self.picker.setAcceptMode(QFileDialog.AcceptSave if save else QFileDialog.AcceptOpen)
        self.picker.setFileMode(QFileDialog.AnyFile if save else QFileDialog.ExistingFile)
        for box in self.picker.findChildren(QDialogButtonBox):
            box.hide()
        for button in self.picker.findChildren(QPushButton):
            if button.text().replace("&", "") in ("Open", "Save", "Cancel"):
                button.hide()
        tree = self.picker.findChild(QTreeView)
        if tree is not None:
            tree.header().setStretchLastSection(False)
            tree.header().setSectionResizeMode(0, QHeaderView.Stretch)
            tree.setColumnWidth(1, 88)
            tree.setColumnWidth(2, 92)
            tree.setColumnWidth(3, 168)
        self.picker.setMinimumHeight(320)
        self.add_widget(self.picker)
        self.set_buttons(("Save" if save else "Open", self.accept_file), ("Cancel", self.reject), False)
        self.picker.fileSelected.connect(lambda _path: self.accept_file())

    def accept_file(self):
        files = [path for path in self.picker.selectedFiles() if path]
        if not files:
            edits = self.picker.findChildren(QLineEdit)
            typed = edits[0].text().strip() if edits else ""
            if typed:
                files = [typed]
        if files:
            self.selected = files[0]
            self.accept()

    def selected_path(self):
        return getattr(self, "selected", "")


def choose_open_file(parent, title, start, filters):
    dialog = FileCardDialog(parent, title, start, filters, save=False)
    return dialog.selected_path() if dialog.exec_() == QDialog.Accepted else ""


def choose_save_file(parent, title, start, filters):
    dialog = FileCardDialog(parent, title, start, filters, save=True)
    return dialog.selected_path() if dialog.exec_() == QDialog.Accepted else ""
