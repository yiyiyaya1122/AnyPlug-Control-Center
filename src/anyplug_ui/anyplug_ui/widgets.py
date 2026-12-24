import csv
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDialogButtonBox, QFileDialog, QFrame, QHeaderView, QHBoxLayout, QLabel,
    QLineEdit, QPlainTextEdit, QPushButton, QTableWidget, QTableWidgetItem, QTreeView, QVBoxLayout, QWidget,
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


class CameraPreview(QWidget):
    """Show the selected ROS camera stream."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(250, 170)
        self.device = None
        self.stream = "RGB"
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

    def present(self, device, stream):
        self.live = False
        self.device, self.stream = device, stream
        self._last_frame = None
        self._image = None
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
