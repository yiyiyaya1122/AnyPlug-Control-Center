"""Run the built-in ROS hand–eye calibration session from the Control Center."""
import json
import os
from pathlib import Path
import re
import sys

from PyQt5.QtCore import QProcess, Qt, QTimer, QUrl
from PyQt5.QtGui import QPixmap
from PyQt5.QtNetwork import QNetworkAccessManager, QNetworkReply, QNetworkRequest
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QLabel, QLineEdit, QPlainTextEdit,
    QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QTabWidget, QWidget,
)

from .calibration_sequence import default_spans
from .legacy import camera_roles
from .widgets import column, label, panel, row

ARM_CHOICES = (("Dobot Pulsa7", "dobot_pulsa7"), ("Flexiv Rizon 4", "flexiv_rizon4"))
SEQUENCE_ACTIONS = ("record_seed", "generate_poses", "start_sequence", "confirm_pose",
                    "pause_sequence", "skip_pose")


def readable_status(text):
    text = (text or "").strip()
    if not text:
        return ""
    lowered = text.lower()
    if "rclerror" in lowered or "rcl_shutdown" in lowered or "context is not valid" in lowered:
        return "Calibration stopped because the ROS connection closed."
    if "traceback" in lowered or "rclpy." in lowered:
        return "Calibration stopped unexpectedly."
    return text.splitlines()[-1]


def set_notice(widget, text, tone="info"):
    widget.setText(text)
    if widget.property("tone") != tone:
        widget.setProperty("tone", tone)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def compact_grid(rows, extra=None):
    grid = QGridLayout()
    grid.setContentsMargins(0, 0, 0, 0)
    grid.setHorizontalSpacing(8)
    grid.setVerticalSpacing(4)
    for row_index, items in enumerate(rows):
        for column_index, (title, widget) in enumerate(items):
            grid.addWidget(label(title, "caption"), row_index, column_index * 2)
            grid.addWidget(widget, row_index, column_index * 2 + 1)
    if extra is not None:
        grid.addWidget(extra, len(rows), 0, 1, 4)
    grid.setColumnStretch(1, 1)
    grid.setColumnStretch(3, 1)
    return grid


def configured_cameras(backend):
    profiles = getattr(backend, "site_profiles", None) or {}
    roles = list(camera_roles(profiles)) if profiles else []
    if not roles:
        devices = getattr(getattr(backend, "profile", None), "devices", ())
        roles = [device.role for device in devices if getattr(device, "kind", "") == "camera"]
    if not roles:
        roles = sorted(getattr(backend, "camera_sources", None) or {})
    return roles


def camera_stream_topics(backend, role):
    streams = (getattr(backend, "camera_sources", None) or {}).get(role) or {}
    rgb = streams.get("RGB")
    image = ""
    if rgb and rgb[0]:
        image = rgb[0][:-11] if rgb[0].endswith("/compressed") else rgb[0]
    if not image:
        spec = (getattr(backend, "site_profiles", None) or {}).get(role) or {}
        suffix = "color/color_raw" if spec.get("model") == "berxel_100e" else "color/image_rect_raw"
        image = f"/{role}/{suffix}"
    return image, image.rsplit("/", 1)[0] + "/camera_info"


class HandEyePanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        launcher = os.environ.get("ANYPLUG_HANDEYE_LAUNCHER")
        self.launcher = Path(launcher).expanduser() if launcher else None
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.output = ""
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.finished.connect(self.finished)
        self.process.stateChanged.connect(self.refresh)
        self.network = QNetworkAccessManager(self)
        self.timer = QTimer(self, interval=500)
        self.timer.timeout.connect(self.poll)
        self.poll_reply = self.action_reply = self.stream = None
        self.snapshot = {}
        self.frame_buffer = bytearray()
        self.process.errorOccurred.connect(self.process_error)
        QApplication.instance().aboutToQuit.connect(self.shutdown)
        self.arm_override = False
        self.camera_override = False
        self.span_override = False

        self.arm = QComboBox()
        for title, model in ARM_CHOICES:
            self.arm.addItem(title, model)
        self.arm.currentIndexChanged.connect(self.choose_arm)

        self.camera = QComboBox()
        self.camera.currentIndexChanged.connect(self.choose_camera)
        self.image = QLineEdit(objectName="calibTopic")
        self.info = QLineEdit(objectName="calibTopic")
        for field in (self.image, self.info):
            field.setReadOnly(True)
            field.setFocusPolicy(Qt.ClickFocus)
        self.mode = QComboBox()
        self.mode.addItem("Eye in hand — camera on robot", "eye-in-hand")
        self.mode.addItem("Eye to hand — fixed camera", "eye-to-hand")
        self.mode.currentIndexChanged.connect(self.choose_mounting)
        self.sampling = QComboBox()
        self.sampling.addItem("Manual", "manual")
        self.sampling.addItem("Semi-Auto", "semi-auto")
        self.sampling.addItem("Auto", "auto")
        self.sampling.currentIndexChanged.connect(self.choose_sampling)
        self.encoding = QComboBox()
        self.encoding.addItem("Raw (K and D)", "--no-image-rectified")
        self.encoding.addItem("Rectified (P, zero distortion)", "--image-rectified")
        self.port = QSpinBox()
        self.port.setRange(1024, 65535)
        self.port.setValue(8050)

        self.pattern = QComboBox()
        self.pattern.addItem("Asymmetric", "asymmetric")
        self.pattern.addItem("Symmetric", "symmetric")
        self.cols, self.rows = QSpinBox(), QSpinBox()
        for field, initial in ((self.cols, 4), (self.rows, 5)):
            field.setRange(2, 30)
            field.setValue(initial)
        self.spacing = QDoubleSpinBox()
        self.spacing.setDecimals(2)
        self.spacing.setRange(0.1, 1000)
        self.spacing.setValue(20)
        self.spacing.setSuffix(" mm")

        self.speed = QSpinBox()
        self.speed.setRange(1, 100)
        self.speed.setValue(10)
        self.speed.setSuffix(" %")
        self.pose_count = QSpinBox()
        self.pose_count.setRange(15, 40)
        self.pose_count.setValue(18)
        self.translation_span = QDoubleSpinBox()
        self.translation_span.setDecimals(1)
        self.translation_span.setRange(1, 200)
        self.translation_span.setSuffix(" mm")
        self.rotation_span = QDoubleSpinBox()
        self.rotation_span.setDecimals(1)
        self.rotation_span.setRange(1, 60)
        self.rotation_span.setSuffix(" °")
        self.confirm_each = QCheckBox("Confirm each step")
        self.confirm_each.setObjectName("calibCheck")
        self.confirm_each.setChecked(True)
        self.translation_span.valueChanged.connect(self.mark_span_override)
        self.rotation_span.valueChanged.connect(self.mark_span_override)
        self.apply_default_spans()

        workcell = QWidget()
        workcell_form = QFormLayout(workcell)
        workcell_form.setContentsMargins(0, 0, 0, 0)
        workcell_form.setHorizontalSpacing(8)
        workcell_form.setVerticalSpacing(4)
        for title, widget in (("Arm", self.arm), ("Camera", self.camera), ("Mounting", self.mode),
                              ("Sampling mode", self.sampling), ("Image geometry", self.encoding),
                              ("RGB image topic", self.image), ("CameraInfo topic", self.info)):
            workcell_form.addRow(label(title, "caption"), widget)
        board = QWidget()
        board_layout = compact_grid((
            (("Grid type", self.pattern), ("Local port", self.port)),
            (("Board columns", self.cols), ("Board rows", self.rows)),
        ))
        board_layout.addWidget(label("Circle spacing", "caption"), 2, 0)
        board_layout.addWidget(self.spacing, 2, 1, 1, 3)
        board.setLayout(board_layout)
        sampling = QWidget()
        sampling.setLayout(compact_grid((
            (("Speed", self.speed), ("Pose count", self.pose_count)),
            (("Translation", self.translation_span), ("Rotation", self.rotation_span)),
        ), extra=self.confirm_each))
        workcell_panel = panel("Work Cell", workcell)
        board_panel = panel("Calibration Board", board)
        self.sampling_panel = panel("Sampling", sampling)
        for item in (workcell_panel, board_panel, self.sampling_panel):
            item.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        setup_body = QWidget(objectName="scrollViewport")
        setup_body.setLayout(column(workcell_panel, board_panel, self.sampling_panel, None, spacing=6))
        setup_body.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        for widget in (self.arm, self.camera, self.mode, self.sampling, self.encoding, self.image, self.info,
                       self.pattern, self.cols, self.rows, self.spacing, self.port, self.speed,
                       self.pose_count, self.translation_span, self.rotation_span):
            widget.setMinimumWidth(0)
            widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.fields = QScrollArea()
        self.fields.setWidgetResizable(True)
        self.fields.setFrameShape(QScrollArea.NoFrame)
        self.fields.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.fields.setWidget(setup_body)
        self.fields.setMinimumWidth(300)
        self.fields.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)

        self.status = label("", "calibNotice", wrap=True)
        self.status.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        self.start = QPushButton("Start calibration", objectName="primary")
        self.start.clicked.connect(self.launch)
        self.stop = QPushButton("Stop calibration", objectName="stop")
        self.stop.clicked.connect(self.stop_session)
        self.preview = label("Waiting for camera preview", "muted")
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumSize(320, 280)
        self.sequence_status = label("", "muted", wrap=True)
        self.summary = label("", "calibSummary", wrap=True)
        self.results = QPlainTextEdit(readOnly=True, objectName="calibLog")
        self.samples = QPlainTextEdit(readOnly=True, objectName="calibLog")
        self.poses = QPlainTextEdit(readOnly=True, objectName="calibLog")
        for box in (self.results, self.samples, self.poses):
            box.setMinimumHeight(88)
            box.setMaximumHeight(144)
        self.action_status = label("", "calibNotice", wrap=True)
        self.session_notice = label("", "calibNotice", wrap=True)
        self.summary.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        self.action_status.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        self.session_notice.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        self.tabs = QTabWidget()
        self.tabs.addTab(self.results, "Result")
        self.tabs.addTab(self.samples, "Samples")
        self.pose_tab = self.tabs.addTab(self.poses, "Poses")
        self.tabs.setMinimumHeight(184)
        self.tabs.setMaximumHeight(184)
        self.actions = {}
        self.action_bar = QWidget()
        self.action_grid = QGridLayout(self.action_bar)
        self.action_grid.setContentsMargins(0, 0, 0, 0)
        self.action_grid.setHorizontalSpacing(8)
        self.action_grid.setVerticalSpacing(6)
        self.action_bar.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        for endpoint, title in (("detect", "Detect board"), ("capture", "Capture sample"),
                                ("delete_last", "Delete last"), ("calibrate", "Solve"), ("save", "Save samples"),
                                ("record_seed", "Record seed pose"), ("generate_poses", "Generate poses"),
                                ("start_sequence", "Start sequence"), ("confirm_pose", "Confirm next"),
                                ("pause_sequence", "Pause"), ("skip_pose", "Skip")):
            button = QPushButton(title, self.action_bar)
            button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            button.clicked.connect(lambda _, name=endpoint: self.command(name))
            self.actions[endpoint] = button
        for name in ("capture", "start_sequence", "confirm_pose", "calibrate"):
            self.actions[name].setObjectName("primary")
        for name in ("pause_sequence", "skip_pose"):
            self.actions[name].setObjectName("warn")
        self.actions["delete_last"].setObjectName("stop")
        for button in self.actions.values():
            button.style().unpolish(button)
            button.style().polish(button)
        detail = QWidget()
        detail.setLayout(column(self.session_notice, self.summary, self.action_status, self.action_bar, self.tabs, spacing=6))
        preview_body = QWidget()
        preview_body.setLayout(column(self.preview, self.sequence_status, spacing=6))
        preview_body.layout().setStretchFactor(self.preview, 1)
        self.session = QSplitter(Qt.Vertical)
        self.session.addWidget(panel("Camera Preview", preview_body))
        self.session.addWidget(panel("Calibration Session", detail))
        self.session.setStretchFactor(0, 1)
        self.session.setStretchFactor(1, 0)
        self.session.setSizes([500, 340])
        left = QWidget()
        left.setLayout(column(self.fields, self.status, row(None, self.start, self.stop), spacing=6))
        left.layout().setStretchFactor(self.fields, 1)
        self.status.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        left_box = panel("Configuration", left)
        left_box.setMinimumWidth(380)
        workspace = QSplitter(Qt.Horizontal)
        workspace.addWidget(left_box)
        workspace.addWidget(self.session)
        workspace.setSizes([460, 760])
        workspace.setStretchFactor(0, 0)
        workspace.setStretchFactor(1, 1)
        self.setLayout(column(workspace))
        self.layout().setStretchFactor(workspace, 1)
        backend.inventory_changed.connect(self.sync_workcell)
        backend.changed.connect(self.refresh)
        self.sync_workcell()

    def choose_arm(self, *_):
        self.arm_override = True
        self.refresh()

    def choose_camera(self, *_):
        self.camera_override = True
        self.apply_camera_topics()
        self.refresh()

    def choose_mounting(self, *_):
        if not self.span_override:
            self.apply_default_spans()
        self.refresh()

    def choose_sampling(self, *_):
        self.confirm_each.setChecked(self.sampling.currentData() == "semi-auto")
        self.refresh()

    def mark_span_override(self, *_):
        self.span_override = True

    def apply_default_spans(self):
        spans = default_spans(self.mode.currentData() or "eye-in-hand")
        self.translation_span.blockSignals(True)
        self.rotation_span.blockSignals(True)
        self.translation_span.setValue(spans["translation_span_mm"])
        self.rotation_span.setValue(spans["rotation_span_deg"])
        self.translation_span.blockSignals(False)
        self.rotation_span.blockSignals(False)

    def sampling_mode(self):
        return self.sampling.currentData() or "manual"

    def sequence_payload(self):
        return dict(
            sampling_mode=self.sampling_mode(), calibration_mode=self.mode.currentData(),
            motion_speed=self.speed.value(), pose_count=self.pose_count.value(),
            translation_span_mm=self.translation_span.value(), rotation_span_deg=self.rotation_span.value(),
            confirm_each_step=self.sampling_mode() == "semi-auto" and self.confirm_each.isChecked(),
        )

    def workcell_arm(self):
        reader = getattr(self.backend, "arm_model", None)
        return reader() if callable(reader) else ""

    def arm_model(self):
        return self.arm.currentData() or self.workcell_arm()

    def sync_arm(self):
        if self.arm_override:
            return
        index = self.arm.findData(self.workcell_arm())
        if index >= 0 and index != self.arm.currentIndex():
            self.arm.blockSignals(True)
            self.arm.setCurrentIndex(index)
            self.arm.blockSignals(False)

    def update_cameras(self):
        selected = self.camera.currentData()
        roles = configured_cameras(self.backend)
        self.camera.blockSignals(True)
        self.camera.clear()
        for role in roles:
            self.camera.addItem(role, role)
        if self.camera_override:
            index = self.camera.findData(selected)
        else:
            index = self.camera.findData("cam_0")
            if index < 0:
                index = 0 if roles else -1
        self.camera.setCurrentIndex(index)
        self.camera.blockSignals(False)
        self.apply_camera_topics()

    def apply_camera_topics(self):
        role = self.camera.currentData()
        if not role:
            self.image.clear()
            self.info.clear()
            self.image.setToolTip("")
            self.info.setToolTip("")
            return
        image, info = camera_stream_topics(self.backend, role)
        self.image.setText(image)
        self.info.setText(info)
        self.image.setToolTip(image)
        self.info.setToolTip(info)
        self.image.setCursorPosition(0)
        self.info.setCursorPosition(0)

    def sync_workcell(self):
        if self.process.state() == QProcess.NotRunning:
            self.sync_arm()
            self.update_cameras()
        self.refresh()

    def refresh(self):
        running = self.process.state() != QProcess.NotRunning
        model = self.arm_model()
        available = model in ("flexiv_rizon4", "dobot_pulsa7")
        camera_ready = bool(self.camera.currentData() and self.image.text() and self.info.text())
        sampling = self.sampling_mode()
        manual = sampling == "manual"
        self.start.setEnabled(not running and available and camera_ready)
        self.stop.setEnabled(running)
        for widget in (self.arm, self.camera, self.mode, self.sampling, self.encoding, self.pattern,
                       self.cols, self.rows, self.spacing, self.port, self.speed, self.pose_count,
                       self.translation_span, self.rotation_span, self.confirm_each):
            widget.setEnabled(not running)
        self.sampling_panel.setVisible(not manual)
        self.confirm_each.setVisible(sampling == "semi-auto")
        self.layout_actions(sampling)
        self.sequence_status.setVisible(not manual)
        self.tabs.setTabVisible(self.pose_tab, not manual)
        idle = running and bool(self.snapshot) and self.action_reply is None
        count = self.snapshot.get("sample_count", 0)
        sequence_state = self.snapshot.get("sequence_state", "idle")
        sequence_active = bool(self.snapshot.get("sequence_active"))
        session_idle = idle and not sequence_active
        for endpoint, permitted in (("detect", self.snapshot.get("camera_ok")),
                                    ("capture", self.snapshot.get("capture_ready")),
                                    ("delete_last", count > 0),
                                    ("calibrate", count >= self.snapshot.get("min_samples", 15)),
                                    ("save", count > 0)):
            self.actions[endpoint].setEnabled(bool(session_idle and permitted and (manual or endpoint not in ("detect", "capture"))))
        sequence_enabled = {
            "record_seed": session_idle and sequence_state in ("idle", "seed_recorded", "poses_ready", "paused", "completed"),
            "generate_poses": session_idle and bool(self.snapshot.get("seed_recorded")) and sequence_state in (
                "seed_recorded", "poses_ready", "paused", "completed"),
            "start_sequence": session_idle and sequence_state in ("poses_ready", "paused"),
            "confirm_pose": idle and sampling == "semi-auto" and sequence_state == "waiting_confirm",
            "pause_sequence": idle and sequence_active,
            "skip_pose": idle and (sequence_active or sequence_state == "paused"),
        }
        for endpoint in SEQUENCE_ACTIONS:
            self.actions[endpoint].setEnabled(bool(sampling != "manual" and sequence_enabled[endpoint]))
        if not running:
            self.sequence_status.setText("" if manual else f"Sequence · Idle · {self.mode.currentText().split(' — ')[0]}")
        elif not manual:
            state = self.snapshot.get("sequence_state_label") or "Idle"
            detail = self.snapshot.get("sequence_message") or self.snapshot.get("motion") or ""
            planned = self.snapshot.get("planned_pose_count") or 0
            index = self.snapshot.get("pose_index") or 0
            progress = f" · {min(index + 1, planned)}/{planned}" if planned else ""
            self.sequence_status.setText(f"Sequence · {state}{progress}" + (f" · {detail}" if detail else ""))
        if running:
            self.status.clear()
        elif not available:
            set_notice(self.status, "Select Dobot Pulsa7 or Flexiv Rizon 4.", "warn")
        elif not camera_ready:
            set_notice(self.status, "Enable a camera in anyplug.machine.yaml, then choose cam_0, cam_1, …", "warn")
        else:
            self.status.clear()
        self.status.setVisible(bool(self.status.text()))
        self.session_notice.setVisible(bool(self.session_notice.text()))
        self.summary.setVisible(bool(self.summary.text()))
        self.action_status.setVisible(bool(self.action_status.text()))

    def layout_actions(self, sampling):
        while self.action_grid.count():
            self.action_grid.takeAt(0)
        if sampling == "manual":
            rows = (("detect", "capture", "delete_last", "calibrate", "save"),)
        elif sampling == "semi-auto":
            rows = (("record_seed", "generate_poses", "start_sequence"),
                    ("confirm_pose", "pause_sequence", "skip_pose"),
                    ("delete_last", "calibrate", "save"))
        else:
            rows = (("record_seed", "generate_poses", "start_sequence"),
                    ("pause_sequence", "skip_pose"),
                    ("delete_last", "calibrate", "save"))
        used = {name for row in rows for name in row}
        columns = max(len(row) for row in rows)
        for row_index, names in enumerate(rows):
            for column_index, name in enumerate(names):
                button = self.actions[name]
                button.setVisible(True)
                self.action_grid.addWidget(button, row_index, column_index)
        for column_index in range(max(columns, self.action_grid.columnCount())):
            self.action_grid.setColumnStretch(column_index, 1 if column_index < columns else 0)
        for name, button in self.actions.items():
            if name not in used:
                button.setVisible(False)

    def launch(self):
        if self.process.state() != QProcess.NotRunning or not self.start.isEnabled():
            return
        image, info = self.image.text().strip(), self.info.text().strip()
        geometry = self.encoding.currentData()
        if not all(re.fullmatch(r"/[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*", topic)
                   for topic in (image, info)) or image == info:
            set_notice(self.status, "The selected camera did not resolve distinct RGB and CameraInfo topics.", "warn")
            self.status.setVisible(True)
            return
        self.output = ""
        self.status.clear()
        self.action_status.clear()
        self.session_notice.clear()
        model = self.arm_model()
        payload = self.sequence_payload()
        args = ["--port", str(self.port.value()), "--calibration-mode", self.mode.currentData(),
                "--color-topic", image, "--camera-info-topic", info, geometry,
                "--grid-type", self.pattern.currentData() or "asymmetric", "--pattern-cols", str(self.cols.value()),
                "--pattern-rows", str(self.rows.value()), "--circle-spacing", str(self.spacing.value() / 1000)]
        sequence_args = ["--sampling-mode", payload["sampling_mode"], "--motion-speed", str(payload["motion_speed"]),
                         "--pose-count", str(payload["pose_count"]),
                         "--translation-span-mm", str(payload["translation_span_mm"]),
                         "--rotation-span-deg", str(payload["rotation_span_deg"]),
                         "--confirm-each-step" if payload["confirm_each_step"] else "--no-confirm-each-step"]
        if model == "flexiv_rizon4" and self.launcher is not None and self.launcher.is_file():
            self.process.setWorkingDirectory(str(self.launcher.parent.parent))
            self.process.start("bash", [str(self.launcher), "--no-open-browser", "--host", "127.0.0.1",
                                       "--no-auto-calibrate", *args])
        else:
            self.process.start(sys.executable, ["-m", "anyplug_ui.calibration_server", "--arm-model", model,
                                               *sequence_args, *args])
        self.timer.start()
        set_notice(self.session_notice, f"Starting calibration on port {self.port.value()}…", "info")
        self.refresh()

    def request(self, path, timeout=None):
        request = QNetworkRequest(QUrl(f"http://127.0.0.1:{self.port.value()}/{path}"))
        if timeout:
            request.setTransferTimeout(timeout)
        return request

    def poll(self):
        if self.process.state() == QProcess.Running and self.poll_reply is None:
            reply = self.network.get(self.request("api/status", 2000))
            self.poll_reply = reply
            reply.finished.connect(lambda: self.response(reply, "poll_reply"))

    def command(self, name):
        if self.actions[name].isEnabled():
            button = self.actions[name]
            set_notice(self.action_status, f"{button.text()}…", "info")
            request = self.request(f"api/{name}", 90000)
            request.setHeader(QNetworkRequest.ContentTypeHeader, "application/json")
            payload = self.sequence_payload() if name in SEQUENCE_ACTIONS else {}
            reply = self.network.post(request, json.dumps(payload).encode())
            self.action_reply = reply
            reply.finished.connect(lambda: self.response(reply, "action_reply"))
            self.refresh()

    def response(self, reply, slot):
        if getattr(self, slot) is not reply:
            reply.deleteLater()
            return
        setattr(self, slot, None)
        try:
            if reply.error() != QNetworkReply.NoError:
                raise ValueError(reply.errorString())
            data = json.loads(bytes(reply.readAll()))
            if not isinstance(data, dict):
                raise ValueError("Invalid response")
            if slot == "poll_reply":
                self.snapshot = data
                self.show_snapshot(data)
                if self.stream is None:
                    self.stream = self.network.get(self.request("video.mjpg"))
                    self.stream.readyRead.connect(self.preview_frame)
                    stream = self.stream
                    stream.finished.connect(lambda: self.finished_stream(stream))
            else:
                message = str(data.get("message", ""))
                set_notice(self.action_status, message, "info" if data.get("ok", True) else "bad")
                self.poll()
        except ValueError as error:
            if slot == "poll_reply":
                self.snapshot = {}
                set_notice(self.summary, f"Waiting for calibration service: {error}", "warn")
            else:
                set_notice(self.action_status, f"Calibration request failed: {error}", "bad")
        finally:
            reply.deleteLater()
            self.refresh()

    def show_snapshot(self, data):
        if self.session_notice.text().startswith("Starting calibration"):
            self.session_notice.clear()
        sampling = data.get("sampling_mode_label") or "Manual"
        self.summary.setText(
            f"{data.get('calibration_mode_label', '')} · {sampling} · {data.get('sample_count', 0)} / "
            f"{data.get('min_samples', 15)} samples\n"
            f"{data.get('camera', '')} · {data.get('robot', '')}\n"
            f"{data.get('pattern', '')} · {data.get('capture_status', '')}"
            + (f"\n{data['motion']}" if data.get("sampling_mode") != "manual" and data.get("motion") else ""))
        result = "\n".join(str(data.get(key, "")) for key in ("result", "result_matrix", "save_path"))
        if self.results.toPlainText() != result:
            self.results.setPlainText(result)
        samples = "\n".join(
            f"{sample['id']}  {sample.get('state', 'captured')}  {sample['pattern']}  {sample['z']}  {sample['robot_position']}"
            for sample in data.get("samples", []))
        if self.samples.toPlainText() != samples:
            self.samples.setPlainText(samples)
        poses = "\n".join(
            f"{pose.get('index', '')}  {pose.get('state', '')}  {pose.get('pose', '')}"
            + (f"  {pose['reason']}" if pose.get("reason") else "")
            for pose in data.get("poses", []))
        if self.poses.toPlainText() != poses:
            self.poses.setPlainText(poses)

    def preview_frame(self):
        if self.stream is None:
            return
        self.frame_buffer.extend(bytes(self.stream.readAll()))
        latest = None
        while (end := self.frame_buffer.find(b"\r\n\r\n")) >= 0:
            headers = self.frame_buffer[:end]
            length = re.search(rb"Content-Length: (\d+)", headers)
            if not length or not 0 < int(length[1]) <= 8_000_000:
                self.stream.abort()
                return
            start = end + 4
            stop = start + int(length[1])
            if len(self.frame_buffer) < stop:
                break
            latest = bytes(self.frame_buffer[start:stop])
            del self.frame_buffer[:stop]
        if len(self.frame_buffer) > 8_004_096:
            self.stream.abort()
            return
        if latest:
            frame = QPixmap()
            if frame.loadFromData(latest, "JPEG"):
                self.preview.setPixmap(frame.scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def finished_stream(self, reply):
        if self.stream is reply:
            self.stream = None
            self.frame_buffer.clear()
        reply.deleteLater()

    def stop_session(self):
        self.timer.stop()
        self.snapshot = {}
        for slot in ("poll_reply", "action_reply", "stream"):
            reply = getattr(self, slot)
            setattr(self, slot, None)
            if reply:
                reply.abort()
        self.preview.setText("Waiting for camera preview")
        self.summary.clear()
        self.action_status.clear()
        self.session_notice.clear()
        self.results.clear()
        self.samples.clear()
        self.poses.clear()
        self.frame_buffer.clear()
        self.process.terminate()

    def read_output(self):
        chunk = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
        self.output = (self.output + chunk)[-2048:]
        if self.output.strip() and self.process.state() != QProcess.NotRunning:
            set_notice(self.session_notice, readable_status(self.output), "info")

    def finished(self, code, _status):
        self.stop_session()
        self.read_output()
        if code > 0:
            detail = readable_status(self.output) if self.output.strip() else ""
            set_notice(self.session_notice, detail or "Calibration stopped unexpectedly.", "bad")
        self.refresh()

    def process_error(self, _error):
        if self.process.state() == QProcess.NotRunning:
            self.output = self.process.errorString()
            set_notice(self.session_notice, readable_status(self.output) or "Calibration process failed.", "bad")
            self.refresh()

    def shutdown(self):
        if self.process.state() != QProcess.NotRunning:
            self.stop_session()
            if not self.process.waitForFinished(800):
                self.process.kill()
                self.process.waitForFinished(800)
