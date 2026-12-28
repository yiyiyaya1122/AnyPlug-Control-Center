"""Fixed-point TCP calibration against a flange pose and an eye-in-hand result."""
import json
import math
import re
import sys
from time import monotonic
from urllib.parse import urlencode

import numpy as np
from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer, QUrl
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtNetwork import QNetworkAccessManager, QNetworkReply, QNetworkRequest
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QInputDialog, QLineEdit,
    QMessageBox, QPushButton, QSizePolicy, QSpinBox, QSplitter, QTableWidgetItem, QWidget,
)

from .handeye import ARM_CHOICES, camera_stream_topics, configured_cameras, readable_status, set_notice
from .tcp_pivot import (CHECK_LIMIT_MM, DEFAULT_MAX_MM, DEFAULT_RMS_MM, distinct, fit,
                        flange_from_status, project, stable_pose)
from .widgets import column, label, panel, row, table

GOLD, BLUE, MINT = "#e7bb67", "#80bfff", "#78ead0"
FREE_MODES = ("free", "free_drive", "6")


def xyz(values):
    return "  /  ".join(f"{value:.2f}" for value in values)


class PickView(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(300, 190)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.image = QImage()
        self.point = None
        self.point_size = None
        self.projections = []
        self.on_change = None
        self.setFocusPolicy(Qt.StrongFocus)
        self.setCursor(Qt.CrossCursor)
        self.setToolTip("Click the TCP centre. Arrow keys nudge by one pixel. Click again to reselect.")

    def set_frame(self, image):
        old_size = self.image.size()
        self.image = image
        if not image.isNull() and self.point_size != image.size():
            self.point = self.point_size = None
        if old_size != image.size() and self.on_change:
            self.on_change()
        self.update()

    def box(self):
        width, height = self.image.width(), self.image.height()
        scale = min(self.width() / width, self.height() / height)
        return QRectF((self.width() - width * scale) / 2, (self.height() - height * scale) / 2,
                      width * scale, height * scale)

    def center(self):
        if not self.image.isNull() and self.point_size == self.image.size():
            return self.point

    def mousePressEvent(self, event):
        if self.image.isNull() or event.button() != Qt.LeftButton:
            return
        box, pos = self.box(), event.localPos()
        if not box.contains(pos):
            return
        x = (pos.x() - box.left()) / box.width() * self.image.width()
        y = (pos.y() - box.top()) / box.height() * self.image.height()
        self.point = (min(self.image.width() - 1, int(x)), min(self.image.height() - 1, int(y)))
        self.point_size = self.image.size()
        if self.on_change:
            self.on_change()
        self.update()

    def keyPressEvent(self, event):
        step = {Qt.Key_Left: (-1, 0), Qt.Key_Right: (1, 0), Qt.Key_Up: (0, -1), Qt.Key_Down: (0, 1)}.get(event.key())
        if self.center() is not None and step:
            self.point = tuple(min(limit - 1, max(0, value + delta)) for value, delta, limit in
                               zip(self.point, step, (self.image.width(), self.image.height())))
            if self.on_change:
                self.on_change()
            self.update()
        else:
            super().keyPressEvent(event)

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#101722"))
        if self.image.isNull():
            painter.setPen(QColor("#a8b7cc"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Waiting for a native-resolution camera frame…")
            painter.end()
            return
        box = self.box()
        painter.drawImage(box, self.image)
        painter.setRenderHint(QPainter.Antialiasing)

        def pixel(pair):
            return QPointF(box.left() + (pair[0] + .5) * box.width() / self.image.width(),
                           box.top() + (pair[1] + .5) * box.height() / self.image.height())

        painter.setBrush(Qt.NoBrush)
        for pair, color in self.projections:
            for stroke, size in (("#142030", 4), (color, 2)):
                painter.setPen(QPen(QColor(stroke), size))
                painter.drawEllipse(pixel(pair), 6, 6)
        if self.center():
            pos = pixel(self.center())
            for stroke, size in (("#261e0a", 4), (GOLD, 2)):
                painter.setPen(QPen(QColor(stroke), size))
                painter.drawLine(pos - QPointF(11, 0), pos + QPointF(11, 0))
                painter.drawLine(pos - QPointF(0, 11), pos + QPointF(0, 11))
        painter.end()


class TcpPanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.network = QNetworkAccessManager(self)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.finished.connect(self.finished)
        self.process.stateChanged.connect(self.refresh)
        self.process.errorOccurred.connect(self.process_error)
        QApplication.instance().aboutToQuit.connect(self.shutdown)
        self.output = ""
        self.active = self.saving = self.results_loaded = False
        self.arm_override = self.camera_override = False
        self.selection = self.result = self.solution = self.validation = self.source = None
        self.samples, self.stamps = [], []
        self.pending = None
        self.state = {}
        self.status_reply = self.frame_reply = self.save_reply = None
        self.status = label("", "calibNotice", wrap=True)
        self.pose = label("Waiting for flange feedback", "mono")
        self.hint = label("Hold the tool centre on a fixed pivot, then record the first pose.", "muted", wrap=True)
        self.metrics = label("", "muted", wrap=True)
        self.old = label("Current    —", "mono")
        self.new = label("Fit        —", "mono")
        self.live = label("Waiting for image", "muted")
        self.pick_info = label("Click the TCP centre in the live image.", "muted", wrap=True)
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
        self.encoding = QComboBox()
        self.encoding.addItem("Raw (K and D)", "--no-image-rectified")
        self.encoding.addItem("Rectified (P, zero distortion)", "--image-rectified")
        self.port = QSpinBox()
        self.port.setRange(1024, 65535)
        self.port.setValue(8051)
        self.start = QPushButton("Start TCP", objectName="primary")
        self.start.setToolTip("Starts a read-only TCP session on this port. Hand-eye uses a different port and can stay idle.")
        self.start.clicked.connect(self.launch)
        self.stop = QPushButton("Stop TCP", objectName="stop")
        self.stop.clicked.connect(self.stop_session)
        self.versions = QComboBox()
        self.versions.currentIndexChanged.connect(self.choose_result)
        self.refresh_button = QPushButton("Refresh results")
        self.refresh_button.clicked.connect(self.catalog)
        self.confirm = QCheckBox("Flange feedback, tool and gripper opening are confirmed")
        self.confirm.setObjectName("calibCheck")
        self.confirm.setToolTip("Confirm the reported pose is the flange. Image picking cannot verify the driver frame.")
        self.confirm.toggled.connect(self.recompute)
        self.trim = QCheckBox("Auto trim")
        self.trim.setChecked(True)
        self.trim.setObjectName("calibCheck")
        self.trim.setToolTip("Drop the worst pose while the maximum residual exceeds 3 mm, up to 4 samples.")
        self.trim.toggled.connect(self.refit)
        self.rms_limit = self._limit("RMS limit", DEFAULT_RMS_MM)
        self.max_limit = self._limit("Maximum residual limit", DEFAULT_MAX_MM)
        self.defaults = QPushButton("Restore defaults")
        self.defaults.clicked.connect(self.reset_limits)
        self.record = QPushButton("Record pose", objectName="primary")
        self.record.clicked.connect(lambda: self.capture(False))
        self.verify = QPushButton("Independent check")
        self.verify.setToolTip("Optional. Touch the same pivot with a new orientation. The error must stay within 3 mm.")
        self.verify.clicked.connect(lambda: self.capture(True))
        self.remove = QPushButton("Delete selected")
        self.remove.clicked.connect(self.delete)
        self.clear = QPushButton("Clear samples")
        self.clear.clicked.connect(self.reset)
        self.save = QPushButton("Save TCP", objectName="primary")
        self.save.clicked.connect(self.review)
        self.view = PickView()
        self.view.on_change = self.project
        self.table = table(("Use", "X", "Y", "Z", "Error"))
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.itemSelectionChanged.connect(self.controls)
        self.table.cellDoubleClicked.connect(self.details)
        self.preview = QTimer(self, interval=80)
        self.preview.timeout.connect(self.fetch_image)
        self.poll = QTimer(self, interval=200)
        self.poll.timeout.connect(self.fetch_status)

        left = QWidget()
        left.setLayout(column(
            panel("TCP session", self._session_bar()),
            panel("Eye-in-hand result", self._result_bar()),
            self.confirm,
            panel("Live image check", self._image_panel()),
            None, spacing=6))
        right = QWidget()
        right.setLayout(column(
            panel("Flange poses", self._sample_panel()),
            panel("TCP relative to flange", self._report_panel()),
            self.status, spacing=6))
        workspace = QSplitter(Qt.Horizontal)
        workspace.addWidget(left)
        workspace.addWidget(right)
        workspace.setStretchFactor(0, 1)
        workspace.setStretchFactor(1, 1)
        self.setLayout(column(workspace))
        self.layout().setStretchFactor(workspace, 1)
        backend.inventory_changed.connect(self.sync_workcell)
        backend.changed.connect(self.refresh)
        self.sync_workcell()
        self.recompute()

    def _limit(self, caption, default):
        field = QDoubleSpinBox()
        field.setRange(.01, 20.0)
        field.setDecimals(2)
        field.setSingleStep(.1)
        field.setValue(default)
        field.setToolTip(f"{caption}, default {default:.2f} mm. Relaxing the limit does not improve accuracy.")
        field.valueChanged.connect(self.recompute)
        return field

    def _session_bar(self):
        body = QWidget()
        body.setLayout(column(
            row(label("Arm", "caption"), self.arm, label("Camera", "caption"), self.camera),
            row(label("Image geometry", "caption"), self.encoding, label("Port", "caption"), self.port),
            row(label("RGB", "caption"), self.image),
            row(label("CameraInfo", "caption"), self.info),
            row(None, self.start, self.stop),
            spacing=6))
        return body

    def _result_bar(self):
        body = QWidget()
        body.setLayout(column(row(self.versions, self.refresh_button), spacing=6))
        return body

    def _image_panel(self):
        body = QWidget()
        body.setLayout(column(self.live, self.view, self.pick_info, spacing=6))
        body.layout().setStretchFactor(self.view, 1)
        return body

    def _sample_panel(self):
        body = QWidget()
        body.setLayout(column(row(self.trim, None), self.pose, self.table,
                              row(self.record, self.verify, self.remove, self.clear),
                              self.hint, spacing=6))
        body.layout().setStretchFactor(self.table, 1)
        return body

    def _report_panel(self):
        body = QWidget()
        limits = row(label("RMS limit"), self.rms_limit, label("Max residual"), self.max_limit,
                     label("mm", "muted"), self.defaults)
        body.setLayout(column(self.old, self.new, limits, self.metrics, self.save, spacing=6))
        return body

    def running(self):
        return self.process.state() != QProcess.NotRunning

    def workcell_arm(self):
        reader = getattr(self.backend, "arm_model", None)
        return reader() if callable(reader) else ""

    def arm_model(self):
        return self.arm.currentData() or self.workcell_arm()

    def choose_arm(self, *_):
        self.arm_override = True
        self.refresh()

    def choose_camera(self, *_):
        self.camera_override = True
        self.apply_camera_topics()
        self.refresh()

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
            return
        image, info = camera_stream_topics(self.backend, role)
        self.image.setText(image)
        self.info.setText(info)
        self.image.setToolTip(image)
        self.info.setToolTip(info)

    def sync_workcell(self):
        if not self.running():
            self.sync_arm()
            self.update_cameras()
        self.refresh()

    def launch(self):
        if self.running() or not self.start.isEnabled():
            return
        image, info = self.image.text().strip(), self.info.text().strip()
        geometry = self.encoding.currentData()
        if not all(re.fullmatch(r"/[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*", topic)
                   for topic in (image, info)) or image == info:
            self.message("The selected camera did not resolve distinct RGB and CameraInfo topics.")
            return
        self.output = ""
        self.process.start(sys.executable, [
            "-m", "anyplug_ui.calibration_server", "--purpose", "tcp", "--arm-model", self.arm_model(),
            "--port", str(self.port.value()), "--color-topic", image, "--camera-info-topic", info, geometry,
        ])
        self.message(f"Starting TCP session on port {self.port.value()}…")
        self.refresh()

    def stop_session(self):
        self.preview.stop()
        self.poll.stop()
        for slot in ("status_reply", "frame_reply"):
            reply = getattr(self, slot)
            setattr(self, slot, None)
            if reply is not None:
                reply.abort()
        self.view.set_frame(QImage())
        self.results_loaded = False
        if self.running():
            self.process.terminate()

    def session_notice(self):
        text = readable_status(self.output)
        if text.startswith("Calibration stopped"):
            return "TCP session stopped."
        return text

    def read_output(self):
        chunk = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
        self.output = (self.output + chunk)[-2048:]
        if self.output.strip() and self.running():
            self.message(self.session_notice() or self.output.strip().splitlines()[-1])

    def finished(self, code, _status):
        self.stop_session()
        detail = self.session_notice()
        if code > 0 and detail and detail != "TCP session stopped.":
            self.message(detail)
        elif self.active:
            self.message("TCP session stopped.")
        self.refresh()

    def process_error(self, _error):
        if not self.running():
            self.message(self.process.errorString() or "TCP session failed.")
            self.refresh()

    def shutdown(self):
        if self.running():
            self.stop_session()
            if not self.process.waitForFinished(800):
                self.process.kill()
                self.process.waitForFinished(800)

    def activate(self, active):
        if self.active == active:
            if active:
                self.refresh()
            return
        self.active = active
        if active:
            self.catalog()
            self.preview.start()
            self.poll.start()
            self.fetch_image()
            self.fetch_status()
        else:
            self.preview.stop()
            self.poll.stop()
            if self.pending is not None:
                self.pending = None
                self.message("Sampling cancelled")
            for slot in ("status_reply", "frame_reply"):
                reply = getattr(self, slot)
                setattr(self, slot, None)
                if reply is not None:
                    reply.abort()
            self.view.set_frame(QImage())
        self.controls()

    def refresh(self):
        running = self.running()
        model = self.arm_model()
        camera_ready = bool(self.camera.currentData() and self.image.text() and self.info.text())
        self.start.setEnabled(not running and model in ("flexiv_rizon4", "dobot_pulsa7") and camera_ready)
        self.stop.setEnabled(running)
        for widget in (self.arm, self.camera, self.encoding, self.port):
            widget.setEnabled(not running)
        if self.active and running:
            if not self.preview.isActive():
                self.preview.start()
            if not self.poll.isActive():
                self.poll.start()
            self.fetch_status()
            self.fetch_image()
        self.controls()

    def message(self, text):
        set_notice(self.status, str(text), "info")
        self.status.setVisible(bool(text))

    def request(self, path, timeout=4000):
        request = QNetworkRequest(QUrl(f"http://127.0.0.1:{self.port.value()}/{path}"))
        request.setTransferTimeout(timeout)
        return request

    def catalog(self):
        if self.saving or not self.running():
            self.versions.clear()
            self.result = None
            self.recompute()
            return
        reply = self.network.get(self.request("api/results"))
        reply.finished.connect(lambda: self._catalog_finished(reply))

    def _catalog_finished(self, reply):
        reply.deleteLater()
        previous = self.selection
        self.versions.blockSignals(True)
        self.versions.clear()
        try:
            data = json.loads(bytes(reply.readAll())) if reply.error() == QNetworkReply.NoError else {}
            for item in data.get("results", []):
                if not item.get("accepted") or item.get("robot_reference_mode") != "flange":
                    continue
                run_id = item["run_id"]
                title = (f"{str(item.get('generated_at', ''))[:19].replace('T', ' ')}  ·  "
                         f"{item.get('image_resolution') or 'unknown size'}  ·  "
                         f"{item.get('recommended_method', '')}")
                self.versions.addItem(title, run_id)
        except (TypeError, ValueError, json.JSONDecodeError):
            pass
        index = next((i for i in range(self.versions.count()) if self.versions.itemData(i) == previous), 0)
        self.versions.setCurrentIndex(index if self.versions.count() else -1)
        self.versions.blockSignals(False)
        self.choose_result()

    def result_path(self):
        return "api/result?" + urlencode(dict(run=self.selection))

    def choose_result(self, *_):
        previous = self.selection
        self.selection = self.versions.currentData()
        self.result = None
        if previous != self.selection:
            self.reset_limits()
        else:
            self.recompute()
        if not self.selection or not self.running():
            if self.active:
                self.message("No accepted flange-referenced eye-in-hand result. Fitting can continue; saving needs a result.")
            return
        key = self.selection
        reply = self.network.get(self.request(self.result_path()))
        reply.finished.connect(lambda: self._result_finished(reply, key))

    def _result_finished(self, reply, key):
        reply.deleteLater()
        if key != self.selection:
            return
        try:
            data = json.loads(bytes(reply.readAll()))
        except (TypeError, ValueError, json.JSONDecodeError):
            self.message("Could not read the selected result")
            return
        if (data.get("ok") is False or data.get("run_id") != key or data.get("calibration_mode") != "eye-in-hand"
                or data.get("robot_reference_mode") != "flange" or not data.get("acceptance", {}).get("passed")):
            self.message(data.get("message") or "The selected result is not usable for TCP calibration")
            return
        self.result = data
        self.recompute()

    def fetch_status(self):
        if not self.active or not self.running() or self.status_reply is not None:
            return
        reply = self.network.get(self.request("api/status", 2000))
        self.status_reply = reply
        reply.finished.connect(lambda: self._status_finished(reply))

    def _status_finished(self, reply):
        if self.status_reply is reply:
            self.status_reply = None
        reply.deleteLater()
        if not self.active:
            return
        try:
            if reply.error() != QNetworkReply.NoError:
                raise ValueError(reply.errorString())
            self.update_status(json.loads(bytes(reply.readAll())))
            if not self.results_loaded:
                self.results_loaded = True
                self.catalog()
        except (TypeError, ValueError, json.JSONDecodeError) as error:
            self.pose.setText(str(error))

    def fetch_image(self):
        if not self.active or not self.running() or self.frame_reply is not None:
            return
        reply = self.network.get(self.request("camera.jpg", 1500))
        self.frame_reply = reply
        reply.finished.connect(lambda: self._frame_finished(reply))

    def _frame_finished(self, reply):
        if self.frame_reply is reply:
            self.frame_reply = None
        reply.deleteLater()
        if not self.active:
            return
        image = QImage()
        if reply.error() == QNetworkReply.NoError:
            payload = bytes(reply.readAll())
            if payload[:1] != b"{":
                image.loadFromData(payload)
        previous = None if self.view.image.isNull() else self.view.image.size()
        self.view.set_frame(image)
        if previous != (None if image.isNull() else image.size()):
            self.project()

    def update_status(self, state):
        self.state = state
        try:
            key, mode, _, pose = flange_from_status(state, monotonic())
            self.pose.setText("Flange  " + xyz(pose[:3, 3]) + " mm")
            self.pose.setToolTip(f"{key}  ·  {mode}")
        except (KeyError, ValueError, TypeError) as error:
            self.pose.setText(str(error) if state else "Waiting for flange feedback")
        if self.pending is not None:
            self._collect(state)

    def capture(self, validation):
        if not self.record.isEnabled() and not validation:
            return
        if validation and not self.verify.isEnabled():
            return
        token = {"rows": [], "started": monotonic(), "validation": validation}
        self.pending = token
        self.controls()
        self.message("Reading the flange. Hold still…")
        self.fetch_status()

    def _collect(self, state):
        token = self.pending
        if token is None:
            return
        try:
            now = monotonic()
            sample = flange_from_status(state, now)
            if self.source and sample[0] != self.source:
                raise ValueError("Flange feedback source changed. Recapture the poses")
            if now - token["started"] > 2.5:
                raise ValueError("Pose capture timed out. Retry")
            if sample[2] >= token["started"] and (not token["rows"] or token["rows"][-1][2] != sample[2]):
                token["rows"].append(sample)
            if len(token["rows"]) < 5 or token["rows"][-1][2] - token["rows"][0][2] < .5:
                return
            pose = stable_pose(token["rows"])
            distinct(pose, self.samples)
            self.source = sample[0]
            if token["validation"]:
                self.validation = pose
            else:
                self.samples.append(pose)
                self.stamps.append(now)
                self.validation = None
            self.pending = None
            self.recompute()
            self.message("Recorded the check pose" if token["validation"] else f"Recorded fitting pose {len(self.samples)}")
        except (ValueError, KeyError, TypeError, np.linalg.LinAlgError) as error:
            self.pending = None
            self.controls()
            self.message(str(error))

    def delete(self):
        index = self.table.currentRow()
        if index < 0:
            return
        if index < len(self.samples):
            self.samples.pop(index)
            self.stamps.pop(index)
        self.validation = None
        if not self.samples:
            self.source = None
            self.reset_limits()
        else:
            self.recompute()
        self.message("Removed the selected sample and cleared the check pose.")

    def reset(self):
        if QMessageBox.question(self, "Clear samples",
                                "Clear the poses and check point on this page? Saved TCP is unchanged.",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        self.source = self.validation = None
        self.samples.clear()
        self.stamps.clear()
        self.confirm.setChecked(False)
        self.reset_limits()
        self.message("Cleared the current poses")

    def details(self, index, _):
        pose = self.samples[index] if index < len(self.samples) else self.validation
        if pose is None:
            return
        QMessageBox.information(self, "Flange pose", "Base frame · millimetres\n" + np.array2string(pose, precision=6))

    def mount(self):
        return (self.result or {}).get("tcp_to_flange_mount") or {}

    def reset_limits(self):
        for field, value in ((self.rms_limit, DEFAULT_RMS_MM), (self.max_limit, DEFAULT_MAX_MM)):
            field.blockSignals(True)
            field.setValue(value)
            field.blockSignals(False)
        self.recompute()

    def fit_current(self):
        return fit(self.samples, self.validation, trim=self.trim.isChecked(),
                   rms_limit_mm=self.rms_limit.value(), max_limit_mm=self.max_limit.value())

    def refit(self):
        self.validation = None
        self.recompute()
        self.message("Refitted. Record a new check pose if needed." if self.samples else
                     "Hold the pivot, then record the first pose.")

    def recompute(self):
        self.solution = None
        count = len(self.samples)
        excluded = []
        tips = (
            "Hold the tool centre on a fixed pivot, then record the first pose.",
            "Keep the same pivot and tilt the wrist, then record.",
            "Tilt about another axis. A single-axis spin cannot fix the tool length.",
            "Record a fourth pose after tilting about the second axis. 6–10 poses are recommended.",
        )
        self.hint.setText(tips[count] if count < 4 else
                          "Add more tilt directions. After the fit passes, an independent check is optional.")
        old = self.mount().get("translation_mm_xyz")
        self.old.setText("Current    " + (xyz(old) if old else "No saved TCP" if self.result else "—"))
        self.new.setText("Fit        —")
        try:
            solution = self.fit_current()
            self.solution = solution
            excluded = solution["excluded_indices"]
            if excluded:
                rows = ", ".join(str(i + 1) for i in excluded)
                self.hint.setText(f"Excluded samples {rows}. Original rows stay in the table. "
                                  f"RMS fell from {solution['raw_rms_mm']:.2f} to {solution['rms_mm']:.2f} mm.")
            if solution["coverage_blocked"]:
                self.hint.setText("Further trimming would lose orientation coverage. Tilt about another axis and add a pose.")
            if not solution["reason"]:
                self.hint.setText("This result already stores the fitted TCP."
                                  if old == solution["xyz_mm"] else
                                  "Fit passed. Check the selected result and projection, then save.")
            self.new.setText("Fit        " + xyz(solution["xyz_mm"]))
            check = solution["check_mm"]
            text = (f"RMS {solution['rms_mm']:.3f}  ·  max {solution['max_mm']:.3f}  ·  check "
                    + ("not measured (optional)" if check is None else f"{check:.3f} / {CHECK_LIMIT_MM:.2f} mm"))
            if solution["reason"]:
                reason = "Cannot save · " + solution["reason"]
            elif not self.result:
                reason = "Select an accepted eye-in-hand result"
            elif not self.confirm.isChecked():
                reason = "Confirm flange feedback before saving"
            else:
                reason = "Fit passed · XYZ only; orientation and hand-eye stay unchanged" if old else "First save needs the verified mounting angles"
            self.metrics.setText(text + "\n" + reason)
        except (ValueError, np.linalg.LinAlgError) as error:
            self.metrics.setText(str(error) if count >= 4 else f"Need {4 - count} more fitting poses.")
        self.table.setRowCount(0)
        poses = self.samples + ([self.validation] if self.validation is not None else [])
        for i, pose in enumerate(poses):
            self.table.insertRow(i)
            error = None
            if self.solution:
                error = self.solution["errors_mm"][i] if i < count else self.solution["check_mm"]
            use = f"{i + 1} · trim" if i in excluded else str(i + 1) if i < count else "check"
            threshold = CHECK_LIMIT_MM if i == count else self.max_limit.value()
            for j, text in enumerate([use, *(f"{value:.2f}" for value in pose[:3, 3]),
                                      "—" if error is None else f"{error:.2f}"]):
                cell = QTableWidgetItem(text)
                cell.setTextAlignment(Qt.AlignCenter)
                if i in excluded:
                    cell.setForeground(QColor(GOLD))
                    cell.setToolTip("Not used in the final fit. Clear Auto trim to include every row.")
                elif i == count or (j == 4 and error is not None and error > threshold):
                    cell.setForeground(QColor(GOLD if error is not None and error > threshold else MINT))
                self.table.setItem(i, j, cell)
        self.project()
        self.controls()

    def project(self):
        self.view.projections = []
        size = (self.view.image.width(), self.view.image.height())
        self.live.setText(f"Live  {size[0]} × {size[1]}" if size[0] else "Waiting for image")
        center = self.view.center()
        text = ("TCP centre  (%d, %d) px" % center if center else
                "Click the TCP centre" if size[0] else "Waiting for the camera")
        if self.result and size[0]:
            for name, offset, color in (("current", self.mount().get("translation_mm_xyz"), BLUE),
                                        ("fit", self.solution and self.solution["xyz_mm"], MINT)):
                if offset is None:
                    continue
                try:
                    uv = project(self.result, offset, size)
                except (KeyError, ValueError, TypeError, ImportError) as error:
                    text += "  ·  " + str(error)
                    break
                self.view.projections.append((uv, color))
                text += f"  ·  {name} {math.dist(uv, center):.1f} px" if center else "  ·  %s (%.0f, %.0f)" % (name, *uv)
        guide = ("Centre selected. Confirm flange feedback, then tick the confirmation box."
                 if center and not self.confirm.isChecked() else
                 "The cross is the image TCP centre. XYZ comes from the fixed-point fit.")
        self.pick_info.setText(text + "\n" + guide)
        self.view.update()

    def controls(self, *_):
        busy = self.pending is not None or self.saving
        ready = (not busy and self.confirm.isChecked() and self.active and self.running())
        hint = "Click Start TCP with the current camera and arm. Hand-eye does not need to be running."
        if self.active and not self.running() and self.status.text() in ("", hint):
            self.message(hint)
        self.trim.setEnabled(not busy)
        for field in (self.rms_limit, self.max_limit, self.defaults, self.confirm, self.refresh_button, self.versions):
            field.setEnabled(not busy)
        self.record.setEnabled(ready)
        self.verify.setEnabled(bool(ready and self.solution and self.solution["fit_passed"]))
        self.remove.setEnabled(not busy and self.table.currentRow() >= 0)
        self.clear.setEnabled(not busy and bool(self.samples))
        old = self.mount().get("translation_mm_xyz")
        unchanged = bool(self.solution and not self.solution["reason"] and old == self.solution["xyz_mm"])
        if self.saving:
            action = "Saving and reading back…"
        elif not self.result:
            action = "Select a valid result"
        elif unchanged:
            action = "Saved · TCP matches the fit"
        else:
            action = "Overwrite TCP" if self.mount() else "Save TCP"
        self.save.setText(action)
        self.save.setToolTip("Only the selected result's TCP position is updated. Orientation and the hand-eye matrix stay unchanged.")
        self.save.setEnabled(bool(ready and self.solution and not self.solution["reason"]
                                  and self.result and not unchanged))

    def review(self):
        if not self.save.isEnabled():
            return
        key, result, old = self.selection, self.result, self.mount()
        solution = self.fit_current()
        if solution["reason"]:
            return
        if old:
            rpy = old.get("orientation_rpy_deg", [])
            if (old.get("parent_frame") != "flange" or old.get("child_frame") != "tcp"
                    or len(rpy) != 3 or not all(map(math.isfinite, rpy))):
                self.message("The saved tool orientation is invalid")
                return
            before = f"Current XYZ   {xyz(old['translation_mm_xyz'])} mm"
            change = f"Change        {xyz(np.subtract(solution['xyz_mm'], old['translation_mm_xyz']))} mm\n"
        else:
            text, ok = QInputDialog.getText(
                self, "First save · tool orientation",
                "The pivot fit only estimates position. Enter the verified Roll Pitch Yaw in degrees,\n"
                "separated by spaces. Rotation is Rz × Ry × Rx.")
            if not ok:
                return
            try:
                rpy = [float(value) for value in text.replace(",", " ").split()]
                if len(rpy) != 3 or not all(abs(value) <= 360 for value in rpy):
                    raise ValueError()
            except ValueError:
                self.message("Enter three mounting angles between −360° and 360°")
                return
            before, change = "This result has no TCP yet", ""
        action = "Overwrite" if old else "Save"
        dialog = QMessageBox(QMessageBox.Warning, f"Confirm {action} TCP", "", parent=self)
        dialog.setTextFormat(Qt.PlainText)
        rows = ", ".join(str(i + 1) for i in solution["excluded_indices"]) or "none"
        relaxed = solution["rms_limit_mm"] > DEFAULT_RMS_MM or solution["max_limit_mm"] > DEFAULT_MAX_MM
        warning = "Limits were relaxed this round. The measured error did not decrease.\n" if relaxed else ""
        check = "not measured (optional)" if solution["check_mm"] is None else f"{solution['check_mm']:.3f} / {CHECK_LIMIT_MM:.2f} mm"
        dialog.setText(
            f"Only the TCP position of this result is {action.lower()}d. The hand-eye matrix stays unchanged.\n"
            f"{key}\n\n{before}\nFit XYZ       {xyz(solution['xyz_mm'])} mm\n{change}"
            f"Mounting      {xyz(rpy)} °  {'(kept)' if old else ''}\n"
            f"Fit {len(solution['kept_indices'])}/{len(self.samples)} samples, excluded: {rows}\n"
            f"RMS {solution['rms_mm']:.3f} / {solution['rms_limit_mm']:.2f} mm, "
            f"max residual {solution['max_mm']:.3f} / {solution['max_limit_mm']:.2f} mm\n"
            f"Independent check {check}\n{warning}\n"
            "Confirm the pivot, tool centre and projection. Reload any consumer of this result afterwards.")
        accept = dialog.addButton("Confirm " + action.lower(), QMessageBox.AcceptRole)
        cancel = dialog.addButton("Cancel", QMessageBox.RejectRole)
        dialog.setDefaultButton(cancel)
        dialog.setEscapeButton(cancel)
        dialog.exec_()
        if dialog.clickedButton() is not accept:
            return
        if key != self.selection or result is not self.result or self.solution != solution or not self.save.isEnabled():
            self.message("The selected result changed. Review it again")
            return
        self.saving = True
        self.controls()
        self._save_after_checks(key, result, solution, rpy, action)

    def _save_after_checks(self, key, result, solution, rpy, action):
        def finish(text):
            self.saving = False
            self.controls()
            self.message(text)

        def readback(reply):
            reply.deleteLater()
            try:
                data = json.loads(bytes(reply.readAll()))
            except (TypeError, ValueError, json.JSONDecodeError):
                finish("Saved, but the result could not be read back")
                return
            mount = data.get("tcp_to_flange_mount") or {}
            if (data.get("run_id") != key or mount.get("parent_frame") != "flange"
                    or mount.get("child_frame") != "tcp" or mount.get("translation_mm_xyz") != solution["xyz_mm"]
                    or mount.get("orientation_rpy_deg") != rpy or data.get("methods") != result["methods"]
                    or data.get("camera_calibration") != result.get("camera_calibration")):
                finish("Readback did not match. Refresh and check the calibration file")
                return
            self.result = data
            self.recompute()
            finish(f"{action}d TCP on the selected result and verified the readback.")

        def saved(reply):
            reply.deleteLater()
            try:
                data = json.loads(bytes(reply.readAll()))
            except (TypeError, ValueError, json.JSONDecodeError):
                finish("Save request failed")
                return
            if not data.get("ok"):
                finish(data.get("message") or "Save request failed")
                return
            follow = self.network.get(self.request(self.result_path()))
            follow.finished.connect(lambda: readback(follow))

        def compare(reply):
            reply.deleteLater()
            try:
                current = json.loads(bytes(reply.readAll()))
            except (TypeError, ValueError, json.JSONDecodeError):
                finish("Could not refresh the result before saving")
                return
            if current != result or key != self.selection or result is not self.result or not self.active:
                finish("The result or page changed. Nothing was written.")
                return
            payload = dict(run_id=key, mount=dict(parent_frame="flange", child_frame="tcp",
                                                 translation_mm_xyz=solution["xyz_mm"],
                                                 orientation_rpy_deg=rpy))
            request = self.request("api/attach_mount", 8000)
            request.setHeader(QNetworkRequest.ContentTypeHeader, "application/json")
            posted = self.network.post(request, json.dumps(payload).encode())
            posted.finished.connect(lambda: saved(posted))

        def idle(reply):
            reply.deleteLater()
            try:
                state = json.loads(bytes(reply.readAll()))
                source, mode, _, _ = flange_from_status(state, monotonic())
                if source != self.source or mode in FREE_MODES:
                    raise ValueError("Leave free-drive, confirm the flange source, then save")
            except (KeyError, ValueError, TypeError, json.JSONDecodeError) as error:
                finish(str(error))
                return
            follow = self.network.get(self.request(self.result_path()))
            follow.finished.connect(lambda: compare(follow))

        status = self.network.get(self.request("api/status"))
        status.finished.connect(lambda: idle(status))
