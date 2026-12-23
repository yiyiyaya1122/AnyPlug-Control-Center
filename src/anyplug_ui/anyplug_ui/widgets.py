import csv
from math import cos, sin
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QLinearGradient, QPainter, QPainterPath, QPen
import numpy as np
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QFileDialog, QFrame, QHeaderView, QHBoxLayout, QLabel,
    QLineEdit, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

AXES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
AXIS_COLORS = ("#4edceb", "#7ee4a7", "#e7bb67", "#93aefb", "#f794b5", "#ff8e72")


def label(text="", name="", wrap=False):
    item = QLabel(text)
    if name:
        item.setObjectName(name)
    item.setTextFormat(Qt.PlainText)
    item.setWordWrap(wrap)
    return item


def set_chip(widget, text, tone=""):
    widget.setText(text)
    if widget.property("tone") != tone:
        widget.setProperty("tone", tone)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def status_tone(status):
    return {"Online": "good", "Ready": "good", "Running": "good", "Receiving": "good",
            "Fault": "bad", "Paused": "warn", "Stale": "warn", "External": "warn"}.get(status, "")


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
        path, _ = QFileDialog.getSaveFileName(
            self, "Export event log", "anyplug-events.csv", "CSV (*.csv)", options=QFileDialog.DontUseNativeDialog)
        if path:
            try:
                with Path(path).open("w", newline="", encoding="utf-8") as file:
                    writer = csv.writer(file)
                    writer.writerow(["time", "level", "device", "module", "message"])
                    writer.writerows(self.filtered())
            except OSError as error:
                QMessageBox.warning(self, "Export failed", str(error))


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


def mock_camera_frame(width, height, role, stream, phase, overlay):
    """Paint a lit washer/socket view so Mock cameras read as a workcell, not a diagram."""
    width, height = max(2, int(width)), max(2, int(height))
    yy, xx = np.mgrid[0:height, 0:width]
    nx = xx / max(width - 1, 1)
    ny = yy / max(height - 1, 1)
    drift = 18 * sin(phase * 0.9 + (1.7 if "global" in role else 0.0))
    rgb = np.zeros((height, width, 3), dtype=np.float32)
    rgb[..., 0] = 42 + 26 * ny
    rgb[..., 1] = 48 + 28 * ny
    rgb[..., 2] = 54 + 30 * ny
    belt = (ny > 0.70) & (ny < 0.94)
    rgb[belt] = (26, 28, 30)
    rgb[belt] += (8 * np.sin((nx[belt] * width + phase * 18) * 0.08))[:, None]
    panel = (nx > 0.16) & (nx < 0.84) & (ny > 0.12) & (ny < 0.74)
    shade = 0.82 + 0.18 * (1 - ny) + 0.06 * (0.5 - nx)
    rgb[panel] = np.stack((222 * shade[panel], 224 * shade[panel], 226 * shade[panel]), axis=-1)
    door_x, door_y = width * 0.50 + drift, height * 0.48
    radius = min(width, height) * 0.20
    dist = np.sqrt((xx - door_x) ** 2 + (yy - door_y) ** 2)
    ring = (dist < radius + 10) & (dist >= radius)
    door = dist < radius
    rgb[ring] = (176, 180, 184)
    glass = 16 + 55 * np.clip(1 - dist / radius, 0, 1) + 18 * np.clip((door_x - xx) / radius, 0, 1)
    rgb[door] = np.stack((glass[door] * 0.55, glass[door] * 0.7, glass[door] * 0.9), axis=-1)
    plate = (np.abs(xx - door_x) < width * 0.085) & (np.abs(yy - door_y) < height * 0.075)
    rgb[plate] = (206, 198, 176)
    for hole in (-width * 0.028, width * 0.028):
        socket = (xx - (door_x + hole)) ** 2 + ((yy - door_y) * 1.15) ** 2 < (min(width, height) * 0.018) ** 2
        rgb[socket] = (22, 18, 16)
        highlight = (xx - (door_x + hole - 4)) ** 2 + ((yy - (door_y - 3)) * 1.15) ** 2 < (min(width, height) * 0.006) ** 2
        rgb[highlight] = (110, 98, 78)
    noise = np.random.default_rng(int(phase * 20) % 1000).normal(0, 2.4, rgb.shape)
    rgb = np.clip(rgb + noise, 0, 255)
    vignette = 1 - 0.22 * ((nx - 0.5) ** 2 + (ny - 0.5) ** 2)
    rgb *= vignette[..., None]
    if stream == "Depth":
        depth = 70 + 110 * ny + 40 * door.astype(np.float32) + 25 * plate.astype(np.float32)
        rgb = np.stack((40 + depth * 0.15, 70 + depth * 0.45, 90 + depth * 0.7), axis=-1)
    elif stream == "Point cloud":
        rgb[:] = (12, 16, 20)
        step = max(6, width // 90)
        for y in range(step, height - step, step):
            for x in range(step, width - step, step):
                dist = ((x - width * 0.5 - drift) ** 2 / width ** 2 + (y / height - 0.5) ** 2) ** 0.5
                color = np.array([40 + 180 * dist, 190 - 80 * dist, 210 - 40 * dist])
                rgb[y:y + 2, x:x + 2] = np.clip(color, 0, 255)
    image = np.ascontiguousarray(rgb.astype(np.uint8))
    frame = QImage(image.data, width, height, 3 * width, QImage.Format_RGB888).copy()
    if overlay and stream == "RGB":
        painter = QPainter(frame)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor("#8df0c0"), 2))
        painter.setBrush(Qt.NoBrush)
        box_w, box_h = width * 0.20, height * 0.18
        painter.drawRect(QRectF(width * 0.50 + drift - box_w / 2, height * 0.48 - box_h / 2, box_w, box_h))
        painter.setPen(QColor("#8df0c0"))
        painter.drawText(QPointF(width * 0.50 + drift - box_w / 2, height * 0.48 - box_h / 2 - 6), "Socket")
        painter.end()
    return frame


class CameraPreview(QWidget):
    """Render a moving synthetic image on demand; no camera is opened."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(250, 170)
        self.device = None
        self.telemetry = False
        self.stream, self.phase = "RGB", 0.
        self.overlay = True
        self._last_frame = None
        self._image = None
        self.live = False

    def present_live(self, device, stream, frame):
        self.live = True
        self.device, self.stream = device, stream
        if frame is not self._last_frame:
            self._last_frame = frame
            self._image = ros_image(frame, stream) if frame is not None else None
        if self.isVisible():
            self.update()

    def present(self, device, stream, phase, available):
        self.live = False
        self.device, self.stream, self.phase, self.telemetry = device, stream, phase, available
        if self.isVisible():
            self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#101922"))
        if self.live:
            painter.setPen(QColor("#9aabbb"))
            if self._image is None or self._image.isNull():
                painter.drawText(self.rect(), Qt.AlignCenter, "Waiting for supported ROS image frames")
            else:
                size = self._image.size()
                size.scale(self.size(), Qt.KeepAspectRatio)
                x = (self.width()-size.width())/2
                y = (self.height()-size.height())/2
                painter.drawImage(QRectF(x, y, size.width(), size.height()), self._image)
                painter.fillRect(QRectF(8, 8, 234, 25), QColor("#101922"))
                painter.setPen(QColor("#73e2ee"))
                painter.drawText(14, 25, f"ROS  /  {self.device.role}  /  {self.stream}")
            return
        if not self.device or not self.telemetry:
            painter.setPen(QColor("#9aabbb"))
            painter.drawText(self.rect(), Qt.AlignCenter, "No camera frames")
            return
        image = mock_camera_frame(self.width(), self.height(), self.device.role, self.stream,
                                  self.phase, self.overlay)
        painter.drawImage(self.rect(), image)
        painter.setFont(QFont("DejaVu Sans Mono", 9))
        painter.setPen(QColor("#73e2ee"))
        painter.drawText(14, 23, f"MOCK FRAME  /  {self.device.role}  /  {self.stream.upper()}")


class ToolPreview(QWidget):
    """Schematic of the selected tool's Mock command state."""
    def __init__(self):
        super().__init__()
        self.kind, self.value = "", None
        self.setMinimumHeight(174)

    def update_tool(self, kind, value):
        self.kind, self.value = kind, value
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
        painter.drawLine(QPointF(-96, 70), QPointF(96, 70))
        painter.drawLine(QPointF(0, -93), QPointF(0, 83))
        painter.setPen(QPen(QColor("#94b6c8"), 1.4))
        painter.setBrush(QColor("#354b5b"))
        painter.drawRoundedRect(QRectF(-31, -71, 62, 18), 4, 4)
        painter.setBrush(QColor("#243f50"))
        painter.drawRoundedRect(QRectF(-64, -54, 128, 62), 8, 8)
        painter.setBrush(QColor("#406275"))
        painter.drawRoundedRect(QRectF(-52, -2, 104, 13), 4, 4)
        painter.setPen(QPen(QColor("#7fe4ee"), 1.6))
        if self.kind == "vacuum":
            painter.setBrush(QColor("#2a5264") if self.value else QColor("#425665"))
            painter.drawRoundedRect(QRectF(-12, 10, 24, 25), 3, 3)
            painter.drawRoundedRect(QRectF(-46, 34, 92, 26), 11, 11)
        else:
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
        painter.setFont(QFont("DejaVu Sans Mono", 9))
        painter.drawText(QRectF(-108, -26, 216, 18), Qt.AlignCenter, self.kind.upper())
        painter.drawText(QRectF(-108, 80, 216, 18), Qt.AlignCenter, "MOCK COMMAND STATE")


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
