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
    QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QLabel, QLineEdit, QPlainTextEdit, QPushButton,
    QSpinBox, QSplitter, QTabWidget, QWidget,
)

from .widgets import column, label, panel, row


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

        self.arm = QComboBox()
        self.arm.addItem("Active workcell arm", None)
        self.arm.addItem("DOBOT PULSA 7", "dobot_pulsa7")
        self.arm.addItem("Flexiv Rizon 4", "flexiv_rizon4")
        self.arm.currentIndexChanged.connect(self.refresh)

        self.camera = QComboBox()
        self.camera.addItem("Manual ROS topics", "")
        self.camera.currentIndexChanged.connect(self.select_camera)
        self.image = QLineEdit(placeholderText="/camera/color/image_raw")
        self.info = QLineEdit(placeholderText="/camera/color/camera_info")
        self.image.setText("/cam0/color/image_rect_raw")
        self.info.setText("/cam0/color/camera_info")
        self.mode = QComboBox()
        self.mode.addItem("Eye in hand — camera on robot", "eye-in-hand")
        self.mode.addItem("Eye to hand — fixed camera", "eye-to-hand")
        self.encoding = QComboBox()
        self.encoding.addItem("Select image geometry", None)
        self.encoding.addItem("Rectified (P, zero distortion)", "--image-rectified")
        self.encoding.addItem("Raw (K and D)", "--no-image-rectified")
        self.encoding.setCurrentIndex(2)
        self.port = QSpinBox()
        self.port.setRange(1024, 65535)
        self.port.setValue(8050)

        self.pattern = QComboBox()
        self.pattern.addItems(["asymmetric", "symmetric"])
        self.cols, self.rows = QSpinBox(), QSpinBox()
        for field, initial in ((self.cols, 4), (self.rows, 5)):
            field.setRange(2, 30)
            field.setValue(initial)
        self.spacing = QDoubleSpinBox()
        self.spacing.setDecimals(2)
        self.spacing.setRange(0.1, 1000)
        self.spacing.setValue(20)
        self.spacing.setSuffix(" mm")

        self.fields = QWidget()
        form = QFormLayout(self.fields)
        for title, widget in (("Arm", self.arm), ("Camera", self.camera), ("Mounting", self.mode), ("RGB image topic", self.image),
                              ("CameraInfo topic", self.info), ("Image geometry", self.encoding), ("Grid type", self.pattern),
                              ("Board columns", self.cols), ("Board rows", self.rows),
                              ("Circle spacing", self.spacing), ("Local port", self.port)):
            form.addRow(title, widget)
        self.status = label("", "muted", wrap=True)
        self.start = QPushButton("Start calibration", objectName="primary")
        self.start.clicked.connect(self.launch)
        self.stop = QPushButton("Stop calibration")
        self.stop.clicked.connect(self.stop_session)
        self.preview = QLabel("Waiting for camera preview", alignment=Qt.AlignCenter)
        self.preview.setMinimumSize(300, 225)
        self.summary = label("", "muted", wrap=True)
        self.results = QPlainTextEdit(readOnly=True)
        self.samples = QPlainTextEdit(readOnly=True)
        self.action_status = label("", "muted", wrap=True)
        tabs = QTabWidget()
        tabs.addTab(self.results, "Result")
        tabs.addTab(self.samples, "Samples")
        self.actions = {}
        for endpoint, title in (("detect", "Detect board"), ("capture", "Capture sample"),
                                ("delete_last", "Delete last"), ("calibrate", "Solve"), ("save", "Save samples")):
            button = QPushButton(title)
            button.clicked.connect(lambda _, name=endpoint: self.command(name))
            self.actions[endpoint] = button
        detail = QWidget()
        detail.setLayout(column(self.summary, self.action_status, row(self.actions["detect"], self.actions["capture"]),
                                row(self.actions["delete_last"], self.actions["calibrate"], self.actions["save"]),
                                tabs))
        self.session = QSplitter(Qt.Horizontal)
        self.session.addWidget(panel("Camera preview", self.preview))
        self.session.addWidget(panel("Calibration session", detail))
        self.session.setSizes([650, 400])
        body = QWidget()
        body.setLayout(column(
            label("Eye in hand: fix the board in the workcell. Eye to hand: mount the board on the robot.",
                  "muted", wrap=True),
            self.fields, row(self.start, self.stop, None), self.status, self.session))
        body.layout().setStretchFactor(self.session, 1)
        self.setLayout(column(panel("Hand–eye calibration", body)))
        backend.inventory_changed.connect(self.update_cameras)
        backend.changed.connect(self.refresh)
        self.update_cameras()

    def update_cameras(self):
        sources = self.backend.camera_sources
        selected = self.camera.currentData()
        self.camera.blockSignals(True)
        self.camera.clear()
        self.camera.addItem("Manual ROS topics", "")
        for role, streams in sorted(sources.items()):
            if streams.get("RGB", ("", ""))[1] == "sensor_msgs/msg/Image":
                self.camera.addItem(role, role)
        index = self.camera.findData(selected)
        self.camera.setCurrentIndex(max(0, index))
        self.camera.blockSignals(False)
        self.refresh()

    def select_camera(self):
        role = self.camera.currentData()
        if role and role in self.backend.camera_sources:
            topic, _ = self.backend.camera_sources[role]["RGB"]
            self.image.setText(topic)
            self.info.setText(topic.rsplit("/", 1)[0] + "/camera_info")
            self.encoding.setCurrentIndex(0)

    def arm_model(self):
        return self.arm.currentData() or self.backend.arm_model()

    def refresh(self):
        running = self.process.state() != QProcess.NotRunning
        model = self.arm_model()
        available = model in ("flexiv_rizon4", "dobot_pulsa7")
        self.start.setEnabled(not running and available)
        self.stop.setEnabled(running)
        self.fields.setVisible(not running)
        self.session.setVisible(running)
        idle = running and bool(self.snapshot) and self.action_reply is None
        count = self.snapshot.get("sample_count", 0)
        for endpoint, permitted in (("detect", self.snapshot.get("camera_ok")),
                                    ("capture", self.snapshot.get("capture_ready")),
                                    ("delete_last", count > 0),
                                    ("calibrate", count >= self.snapshot.get("min_samples", 15)),
                                    ("save", count > 0)):
            self.actions[endpoint].setEnabled(bool(idle and permitted))
        if not running and not self.output:
            message = "Use a ROS RGB image and its matching CameraInfo. Sampling is manual."
            if model == "dobot_pulsa7":
                message = "PULSA 7 calibration uses User 0 / Tool 0. Keep the arm still during each capture."
            elif not available:
                message = "Select a Flexiv Rizon 4 or DOBOT PULSA 7 workcell."
            self.status.setText(message)

    def launch(self):
        if self.process.state() != QProcess.NotRunning or not self.start.isEnabled():
            return
        image, info = self.image.text().strip(), self.info.text().strip()
        geometry = self.encoding.currentData()
        if not all(re.fullmatch(r"/[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*", topic)
                   for topic in (image, info)) or image == info:
            self.status.setText("Enter two distinct absolute ROS topics for RGB and CameraInfo.")
            return
        if not geometry:
            self.status.setText("Select raw or rectified to match the image publisher.")
            return
        self.output = ""
        self.action_status.clear()
        model = self.arm_model()
        args = ["--port", str(self.port.value()), "--calibration-mode", self.mode.currentData(),
                "--color-topic", image, "--camera-info-topic", info, geometry,
                "--grid-type", self.pattern.currentText(), "--pattern-cols", str(self.cols.value()),
                "--pattern-rows", str(self.rows.value()), "--circle-spacing", str(self.spacing.value() / 1000)]
        if model == "flexiv_rizon4" and self.launcher is not None and self.launcher.is_file():
            self.process.setWorkingDirectory(str(self.launcher.parent.parent))
            self.process.start("bash", [str(self.launcher), "--no-open-browser", "--host", "127.0.0.1",
                                       "--no-auto-calibrate", *args])
        else:
            self.process.start(sys.executable, ["-m", "anyplug_ui.calibration_server", "--arm-model", model, *args])
        self.timer.start()
        self.status.setText(f"Starting calibration on port {self.port.value()}…")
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
            self.action_status.setText(f"{button.text()}…")
            request = self.request(f"api/{name}", 90000)
            request.setHeader(QNetworkRequest.ContentTypeHeader, "application/json")
            reply = self.network.post(request, b"")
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
                self.action_status.setText(str(data.get("message", "")))
                self.poll()
        except ValueError as error:
            if slot == "poll_reply":
                self.snapshot = {}
                self.summary.setText(f"Waiting for calibration service: {error}")
            else:
                self.action_status.setText(f"Calibration request failed: {error}")
        finally:
            reply.deleteLater()
            self.refresh()

    def show_snapshot(self, data):
        self.summary.setText(
            f"{data.get('calibration_mode_label', '')} · {data.get('sample_count', 0)} / "
            f"{data.get('min_samples', 15)} samples\n"
            f"{data.get('camera', '')} · {data.get('robot', '')}\n"
            f"{data.get('pattern', '')} · {data.get('capture_status', '')}")
        result = "\n".join(str(data.get(key, "")) for key in ("result", "result_matrix", "save_path"))
        if self.results.toPlainText() != result:
            self.results.setPlainText(result)
        samples = "\n".join(f"{sample['id']}  {sample['pattern']}  {sample['z']}  {sample['robot_position']}"
                            for sample in data.get("samples", []))
        if self.samples.toPlainText() != samples:
            self.samples.setPlainText(samples)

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
        self.results.clear()
        self.samples.clear()
        self.frame_buffer.clear()
        self.process.terminate()

    def read_output(self):
        chunk = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
        self.output = (self.output + chunk)[-2048:]
        if self.output.strip():
            self.status.setText(self.output.strip().splitlines()[-1])

    def finished(self, code, _status):
        self.stop_session()
        self.read_output()
        detail = self.output.strip().splitlines()[-1] if self.output.strip() and code > 0 else ""
        self.status.setText(f"Calibration exited ({code}). {detail}" if code > 0 else "Calibration stopped.")
        self.refresh()

    def process_error(self, _error):
        if self.process.state() == QProcess.NotRunning:
            self.output = self.process.errorString()
            self.status.setText(self.output)
            self.refresh()

    def shutdown(self):
        if self.process.state() != QProcess.NotRunning:
            self.stop_session()
            if not self.process.waitForFinished(800):
                self.process.kill()
                self.process.waitForFinished(800)
