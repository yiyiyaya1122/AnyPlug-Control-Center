"""Single-action AUBO panel. Editing, preview and telemetry never dispatch commands."""
import os
from threading import Thread
from time import monotonic

from PyQt5.QtCore import pyqtSignal
from .aubo_manual import MODE_ACTIONS, MODES, MOVES, SPEEDS, Request, SingleCommand, check_state, check_target
from math import degrees, radians, isfinite
import numpy as np
from scipy.spatial.transform import Rotation

from PyQt5.QtCore import Qt, QLocale, QTimer
from PyQt5.QtWidgets import (QAbstractSpinBox, QApplication, QDialog, QDoubleSpinBox, QFrame, QGridLayout,
                             QPushButton, QLineEdit, QSpinBox, QComboBox, QWidget)
from .scene import RobotScene
from .widgets import column, label, row, set_chip


class TypedOnlySpin:
    """AUBO parameters change by typing, never by wheel or step controls."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.setButtonSymbols(QAbstractSpinBox.NoButtons)

    def wheelEvent(self, event):
        event.ignore()

    def stepBy(self, steps):
        pass


class TypedSpinBox(TypedOnlySpin, QSpinBox):
    pass


class TypedDoubleSpinBox(TypedOnlySpin, QDoubleSpinBox):
    pass


class HoldButton(QPushButton):
    def mousePressEvent(self, event):
        super().mousePressEvent(event)
        if event.button() == Qt.LeftButton and self.isDown():
            self.pointer_held = True

    def mouseReleaseEvent(self, event):
        self.pointer_held = False
        super().mouseReleaseEvent(event)

    def leaveEvent(self, event):
        self.pointer_held = False
        super().leaveEvent(event)


class Review(QDialog):
    """Only a continuous pointer hold can approve the frozen request."""
    def __init__(self, parent, req, description):
        super().__init__(parent)
        self.setWindowTitle("Real hardware · " + req.action)
        self.setStyleSheet("QDialog {background: #111820;}")
        self.setMinimumWidth(440)
        self.approved = False
        self.confirm = HoldButton("Hold 2 s to send · " + req.action, objectName="primary")
        self.confirm.pointer_held = False
        self.confirm.setAutoDefault(False)
        self.confirm.setFocusPolicy(Qt.NoFocus)
        cancel = QPushButton("Cancel")
        cancel.setDefault(True)
        cancel.clicked.connect(self.reject)
        self.hold = QTimer(self, singleShot=True, interval=2000)
        self.hold.setTimerType(Qt.PreciseTimer)
        self.hold.timeout.connect(self.approve)
        self.confirm.pressed.connect(lambda: self.hold.start())
        self.confirm.released.connect(self.hold.stop)
        self.expiry = QTimer(self, singleShot=True, interval=30000)
        self.expiry.timeout.connect(self.reject)
        self.expiry.start()
        self.watch = QTimer(self, interval=100)
        self.watch.timeout.connect(lambda: self.validate(parent, req))
        self.watch.start()
        body = column(label("AUBO-iS7    /    " + req.address, "caption"),
                      label(description, "mono", wrap=True),
                      label("Real hardware. Verify the path, clear the work area and keep the pendant accessible. "
                            "This panel does not detect obstacles.", "muted", wrap=True),
                      row(cancel, self.confirm), spacing=14)
        body.setContentsMargins(20, 20, 20, 20)
        self.setLayout(body)

    def validate(self, panel, req):
        try:
            panel.validate(req)
        except (ValueError, KeyError, TypeError):
            self.reject()

    def approve(self):
        if self.isActiveWindow() and self.confirm.isDown() and self.confirm.pointer_held:
            self.approved = True
            self.accept()


def control_card(title, *items):
    box = QFrame(objectName="controlCard")
    layout = column(label(title, "section"), *items, spacing=8)
    layout.setContentsMargins(10, 10, 10, 10)
    box.setLayout(layout)
    return box


class TargetPage:
    def __init__(self, joints):
        self.joints = joints
        self.axes = ("J1", "J2", "J3", "J4", "J5", "J6") if joints else ("X", "Y", "Z", "RX", "RY", "RZ")
        self.current = None
        self.line = QLineEdit()
        self.line.setPlaceholderText("j1, j2, j3, j4, j5, j6" if joints else "x, y, z, rx, ry, rz")
        self.line.setAccessibleName("Joint angles in degrees" if joints else "Base TCP in mm and rad")
        self.line.setToolTip("Six comma-separated values. " + ("Degrees." if joints else "XYZ in mm, RX RY RZ in rad."))
        self.line.setMaxLength(240)
        self.use = QPushButton("Use current angles" if joints else "Use current pose")
        self.use.clicked.connect(self.use_current)
        self.speed = TypedDoubleSpinBox()
        self.speed.setLocale(QLocale.c())
        self.speed.setDecimals(1)
        self.speed.setRange(*SPEEDS["MoveJ" if joints else "MoveL"])
        self.speed.setValue(1. if joints else 10.)
        if not joints:
            self.speed.setToolTip("Requested TCP speed. The controller checks its active limit before each move.")
        self.speed.setSuffix(" °/s" if joints else " mm/s")
        self.speed.setMaximumWidth(110)
        self.speed_hint = label("", "caption")
        self.speed.valueChanged.connect(self.update_speed_hint)
        self.update_speed_hint()
        self.move = QPushButton("Move to joints" if joints else "Move to pose", objectName="primary")
        self.move.setToolTip("Review the joint target." if joints else "Click to send one MoveL after controller checks.")
        self.status = label("", "muted", wrap=True)
        self.card = control_card("Joint angles" if joints else "Cartesian pose",
                                self.line,
                                row(label("J1–J6 · °" if joints else "Base · XYZ mm / RX RY RZ rad", "caption")),
                                row(label("MoveJ speed" if joints else "MoveL speed", "caption"), None, self.speed),
                                self.speed_hint,
                                row(self.use, self.move), self.status)

    def update_speed_hint(self, *_):
        unit = "°/s" if self.joints else "mm/s"
        self.speed_hint.setText(
            f"Selected · {self.speed.value():g} {unit}    /    "
            f"Input range · {self.speed.minimum():g}–{self.speed.maximum():g} {unit}")

    def values(self):
        try:
            values = tuple(float(v.strip()) for v in self.line.text().split(","))
        except ValueError:
            raise ValueError("Enter six comma-separated numbers.")
        if len(values) != 6 or not all(map(isfinite, values)):
            raise ValueError("Enter six finite numbers.")
        return values

    def update_sample(self, values):
        self.current = values
        self.use.setEnabled(values is not None)

    def use_current(self):
        if self.current is not None:
            self.line.setText(", ".join(f"{v:.5f}" for v in self.current))
            self.line.setCursorPosition(0)


class AuboPanel(QWidget):
    busy_changed = pyqtSignal()
    finished = pyqtSignal(bool, str)
    progress = pyqtSignal(str)

    def __init__(self, models, backend=None, scene=None):
        super().__init__()
        self.scene = scene
        self.models = models
        self.backend = backend
        self.manual = bool(getattr(backend, "managed", False) and getattr(backend, "legacy", False)
                           and os.getenv("ANYPLUG_AUBO_MANUAL") == "true")
        self.data = self.command = None
        self.workers = 0
        self.stopping = self.reviewing = False
        self.finished.connect(self.done)
        self.progress.connect(self.report)
        self.device = None
        self.identity = label("Waiting for AUBO feedback", "muted", wrap=True)
        self.safety = label("", "chip")
        self.mode = label("", "chip")
        self.mode_select = QComboBox()
        self.mode_select.setObjectName("auboOperationalMode")
        self.mode_select.addItem("手动 · Manual", "Manual")
        self.mode_select.addItem("自动 · Automatic", "Automatic")
        self.mode_select.addItem("本地/受限 · Disabled", "Disabled")
        self.mode_select.model().item(2).setEnabled(False)
        self.mode_select.setPlaceholderText("模式未知")
        self.mode_select.setCurrentIndex(-1)
        self.mode_select.setMinimumWidth(150)
        self.mode_select.setToolTip("切换控制柜操作模式；自动模式下禁用手动运动。")
        self.mode_select.activated[int].connect(self.select_mode)
        self.joints = TargetPage(True)
        self.tcp = TargetPage(False)
        self.power = QPushButton("Power on")
        self.enable = QPushButton("Enable robot")
        self.disable = QPushButton("Disable robot")
        self.clear = QPushButton("Clear alarm")
        self.clear.setToolTip("Clear a protective/collision stop after resolving its cause. Other faults require the pendant.")
        self.start_drag = QPushButton("Start drag")
        self.stop_drag = QPushButton("Stop drag")
        self.global_speed = TypedSpinBox()
        self.global_speed.setRange(1, 100)
        self.global_speed.setValue(20)
        self.global_speed.setSuffix(" %")
        self.global_speed.setMaximumWidth(110)
        self.global_speed_hint = label("", "caption")
        self.global_speed.valueChanged.connect(self.update_global_speed_hint)
        self.update_global_speed_hint()
        self.set_speed = QPushButton("Set global speed")
        self.fraction_feedback = label("", "caption")
        self.reason = label("", "muted", wrap=True)
        self.result = label("", "mono", wrap=True)
        self.result.hide()
        self.actions = {self.power: "Power on", self.enable: "Enable",
                        self.disable: "Disable", self.clear: "Clear alarm",
                        self.start_drag: "Start drag", self.stop_drag: "Stop drag",
                        self.set_speed: "Set speed",
                        self.joints.move: "MoveJ", self.tcp.move: "MoveL"}
        for button, action in self.actions.items():
            button.clicked.connect(lambda _, a=action: self.review(a))
        self.step_frame = QComboBox()
        self.step_frame.addItem("视角 · View", "View")
        self.step_frame.addItem("基座 · Base", "Base")
        self.step_frame.addItem("工具 · TCP", "Tool")
        self.step_frame.setCurrentIndex(0 if scene is not None else 1)
        self.frame_hint = label("", "muted", wrap=True)
        self.step_frame.currentIndexChanged.connect(self.frame_changed)
        if scene is not None:
            scene.view_changed.connect(self.frame_changed)
        self.frame_changed()
        self.step = TypedDoubleSpinBox()
        self.step.setLocale(QLocale.c())
        self.step.setDecimals(1)
        self.step.setRange(.1, 100.)
        self.step.setValue(10.)
        self.step.setSuffix(" mm")
        self.nudges = {}
        for axis in range(3):
            for sign in (1, -1):
                button = QPushButton(("+" if sign == 1 else "-") + "xyz"[axis])
                button.setToolTip("One straight-line step in the selected step frame, using the MoveL speed below.")
                button.clicked.connect(lambda _, a=axis, d=sign: self.nudge(a, d))
                self.nudges[axis, sign] = button
        self.preview = QPushButton("Preview joint target")
        self.preview.clicked.connect(self.show_preview)
        self.preview.setEnabled(False)
        self.joints.line.textChanged.connect(self.refresh_target_buttons)
        self.tcp.line.textChanged.connect(self.refresh_target_buttons)
        robot = control_card("Robot", self.power, row(self.enable, self.disable), self.clear,
                             row(self.start_drag, self.stop_drag),
                             row(label("Global speed", "caption"), None, self.global_speed),
                             self.global_speed_hint, self.set_speed, self.fraction_feedback,
                             label("Speed fraction scales motion requests; actual speed depends on the path and controller limits.",
                                   "muted", wrap=True),
                             row(self.mode, self.safety, None), self.reason)
        step = column(label("AUBO step", "section"),
                      row(label("步进坐标系", "caption"), self.step_frame), self.frame_hint, self.step,
                      *(row(self.nudges[a, 1], self.nudges[a, -1]) for a in range(3)))
        self.setLayout(column(robot, step, self.tcp.card, self.joints.card,
                              self.preview, self.result, None, spacing=8))
        self.update_sample(None, None)

    def update_global_speed_hint(self, *_):
        self.global_speed_hint.setText(
            f"Selected · {self.global_speed.value()} %    /    "
            f"Input range · {self.global_speed.minimum()}–{self.global_speed.maximum()} %")

    def select_mode(self, index):
        target = self.mode_select.itemData(index)
        actual = self.data.get("operational_mode") if self.data else None
        self.sync_mode_selector()
        if target in MODE_ACTIONS.values() and target != actual:
            self.review(next(action for action, mode in MODE_ACTIONS.items() if mode == target))

    def sync_mode_selector(self):
        actual = self.data.get("operational_mode") if self.data else None
        self.mode_select.setCurrentIndex(self.mode_select.findData(actual))
        self.mode_select.setEnabled(bool(actual in ("Manual", "Automatic", "Disabled")
            and not self.blocker("Manual mode")))

    def frame_changed(self, *_):
        name = self.step_frame.currentData()
        if self.scene is not None:
            self.scene.set_step_frame(name)
        self.frame_hint.setText({
            "Base": "沿控制柜 Base 的 X / Y / Z 轴步进。",
            "Tool": "沿当前 TCP 的 X / Y / Z 轴步进。",
            "View": "X 朝向观察者，Y 向画面右侧，Z 沿基座向上。旋转模型会改变步进方向。",
        }[name])

    def step_rotation(self):
        name = self.step_frame.currentData()
        if name == "Base":
            return np.eye(3)
        if name == "Tool" and self.data:
            return Rotation.from_euler("xyz", self.data["tcp"][3:]).as_matrix()
        if name == "View" and self.scene is not None:
            return self.scene.step_rotation(name)
        raise ValueError("View unavailable without a model viewport")

    def nudge(self, axis, sign):
        if self.command or self.reviewing:
            self.report("Command in progress · repeat request not sent.")
            return
        if not self.data:
            self.report("Waiting for live controller feedback.")
            return
        try:
            rotation = self.step_rotation()
            delta = rotation[:, axis] * (sign * self.step.value()/1000.)
            target = list(self.data["tcp"])
            target[:3] = [float(value) for value in np.asarray(target[:3]) + delta]
            self.review("MoveL", tuple(target))
        except ValueError as exc:
            self.report(str(exc))

    def blocker(self, action=None):
        if not self.manual:
            return "Manual commands disabled for this session."
        b = self.backend
        if not self.data or not b.available("arm_main") or b.manager_time is None:
            return "Waiting for live controller feedback."
        d = b.managed_device("arm_main") or {}
        profile = d.get("active") or {}
        age = d.get("age_ms")
        if (d.get("state") != "Ready" or profile.get("model") != "aubo_is7"
                or profile.get("configuration", {}).get("address") != self.data["address"]
                or self.data["variant"] != "P0" or b.manager_busy):
            return "Check the active AUBO driver and station."
        if age is None or not 0 <= age / 1000 + monotonic() - b.manager_time < 1.:
            return "Feedback stale. Commands locked."
        if self.data["safety"] != "Normal" and not (action == "Clear alarm" and self.data["safety"] == "ProtectiveStop"):
            return "Locked · " + self.data["safety"] + ". Check the pendant."
        if action not in MODE_ACTIONS and self.data.get("operational_mode") not in ("Manual", "Disabled"):
            return "手动控制需使用 Manual 或本地受限模式；当前：" + str(self.data.get("operational_mode", "Unknown"))
        return ""

    def refresh_actions(self):
        self.sync_mode_selector()
        reason = self.blocker()
        mode = self.data["mode"] if self.data else ""
        ready_to_move = not reason and mode == "Running" and not self.data.get("handguide", False)
        for button, action in self.actions.items():
            if action in MOVES:
                continue
            ready = not self.blocker(action) and mode in MODES[action]
            dragging = bool(self.data and self.data.get("handguide", False))
            if action == "Stop drag":
                ready = ready and dragging
            elif action != "Clear alarm":
                ready = ready and not dragging
            if action == "Clear alarm":
                ready = ready and self.data["safety"] == "ProtectiveStop"
            button.setEnabled(ready)
        for button in self.nudges.values():
            button.setEnabled(ready_to_move)
        self.refresh_target_buttons()
        self.reason.setText(reason or {"PowerOff": "Power on only. Brakes stay engaged.",
                            "Idle": "Enable releases the brakes. Verify the payload first.",
                            "Running": ("Hand-guiding active" if self.data.get("handguide", False)
                                        else "MoveL and XYZ steps execute on click.")}.get(mode, "Waiting for stable mode."))

    def refresh_target_buttons(self):
        for page in (self.joints, self.tcp):
            has_target = bool(page.line.text().strip())
            page.move.setEnabled(has_target)
            reason = self.blocker() if has_target else ""
            if has_target and not reason and self.data["mode"] != "Running":
                reason = "Robot must be Running."
            if has_target and not reason and self.data.get("handguide", False):
                reason = "Stop drag before motion."
            page.status.setText(reason if has_target else "")
        self.preview.setEnabled(self.device is not None and bool(self.joints.line.text().strip()))

    def validate(self, req):
        error = self.blocker(req.action)
        if error:
            raise ValueError(error)
        check_target(req)
        check_state(req, self.data)

    def make_request(self, action, override=None):
        target, speed = (), 0.
        if action in MOVES:
            page = self.joints if action == "MoveJ" else self.tcp
            values = page.values() if override is None else ()
            target = override if override is not None else (tuple(map(radians, values)) if action == "MoveJ" else
                      tuple(v/1000 for v in values[:3]) + values[3:])
            speed = page.speed.value()
        return Request(action, self.data["address"], tuple(self.data["position"]),
                       tuple(self.data["tcp"]), target, speed,
                       self.global_speed.value()/100. if action == "Set speed" else 0.)

    def report(self, text):
        self.result.setText(text)
        self.result.show()

    def review(self, action, override=None):
        if self.command or self.reviewing:
            self.report("Command in progress · repeat request not sent.")
            return
        if not self.data:
            self.report("Waiting for live controller feedback.")
            return
        try:
            req = self.make_request(action, override)
            self.validate(req)
            if action == "MoveJ":
                if action in MOVES:
                    page = self.joints if action == "MoveJ" else self.tcp
                    description = ("MoveJ · joints" if page.joints else "MoveL · Base TCP") + "    " + page.speed.text()
                    values = tuple(map(degrees, req.target)) if page.joints else tuple(v*1000 for v in req.target[:3]) + req.target[3:]
                    for axis, current, target in zip(page.axes, page.current, values):
                        description += f"\n{axis:3} {current:11.5f}  →  {target:.5f}"
                else:
                    description = ("Power on · keep brakes engaged" if action == "Power on" else
                                   "Enable · release brakes. Verify mounting, payload and TCP.")
                self.reviewing = True
                self.refresh_actions()
                dialog = Review(self, req, description)
                accepted = dialog.exec_() == QDialog.Accepted and dialog.approved
                dialog.deleteLater()
                if not accepted:
                    self.report("Review closed · nothing sent.")
                    return
            self.validate(req)
            self.command = SingleCommand(req)
            self.command.on_feedback = lambda feedback: self.progress.emit(req.action + " · " + feedback.phase)
            self.backend.aubo_command_active = True
            self.report(action + " · checking controller…")
            self.busy_changed.emit()
            self.launch(self.command.run, False)
        except (ValueError, KeyError, TypeError) as exc:
            self.report(str(exc))
        finally:
            self.reviewing = False
            self.refresh_actions()

    def moving(self):
        return bool(self.command and self.command.req.action in MOVES and not self.stopping)

    def request_stop(self):
        if self.moving():
            self.stopping = True
            self.report("Stop requested · verify on pendant.")
            self.busy_changed.emit()
            self.launch(self.command.stop, True)

    def launch(self, fn, stop):
        self.workers += 1
        def worker():
            try:
                result = fn()
            except Exception as exc:
                result = ("Check pendant · " if self.command.sent.is_set() else "Blocked · ") + str(exc)
            self.finished.emit(stop, result)
        Thread(target=worker, daemon=True).start()

    def done(self, stop, result):
        self.workers -= 1
        if stop or not self.stopping:
            self.report(result)
        if not self.workers:
            self.command = None
            self.backend.aubo_command_active = False
            self.stopping = False
            self.refresh_actions()
            self.busy_changed.emit()

    def update_sample(self, device, data):
        if (not data or data.get("simulation") is not False or data.get("model") != "aubo_iS7"
                or any(len(data.get(key, ())) != 6 or not all(map(isfinite, data[key]))
                       for key in ("position", "tcp"))):
            self.data = self.device = None
            self.preview.setEnabled(False)
            self.refresh_actions()
            self.identity.setText("Waiting for live feedback")
            set_chip(self.safety, "Safety unknown", "warn")
            set_chip(self.mode, "Offline", "warn")
            self.joints.update_sample(None)
            self.tcp.update_sample(None)
            return
        self.data = data
        self.refresh_actions()
        self.device = device
        self.identity.setText(f"AUBO-iS7 · {data['variant']}    {data['address']}:9012")
        set_chip(self.mode, data["mode"], "cyan")
        set_chip(self.safety, data["safety"], "good" if data["safety"] == "Normal" else "bad")
        fraction = data.get("speed_fraction")
        self.fraction_feedback.setText("Controller applied · —" if fraction is None else
                                       f"Controller applied · {fraction*100:g} %")
        self.joints.update_sample(tuple(map(degrees, data["position"])))
        self.tcp.update_sample(tuple(x * 1000 for x in data["tcp"][:3]) + tuple(data["tcp"][3:]))
        self.refresh_target_buttons()

    def show_preview(self):
        if self.device is None or not self.joints.line.text().strip():
            return
        dialog = QDialog(self)
        dialog.setWindowTitle("AUBO-iS7 · Offline joint preview")
        dialog.setStyleSheet("QDialog {background: #111820;}")
        dialog.resize(780, 600)
        scene = RobotScene(self.models)
        try:
            target = tuple(map(radians, self.joints.values()))
        except ValueError as exc:
            self.report(str(exc))
            dialog.deleteLater()
            return
        scene.set_state(self.device, target, "offline_target")
        close = QPushButton("Close preview")
        close.clicked.connect(dialog.accept)
        layout = column(label("Offline target · no robot commands", "section"), scene,
                        label("This shows the final pose only. Travel, limits and collisions are not checked.", "muted", wrap=True),
                        row(None, close))
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setStretch(1, 1)
        dialog.setLayout(layout)
        dialog.exec_()
        dialog.deleteLater()
