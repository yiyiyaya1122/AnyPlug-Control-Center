import os
from math import degrees, isfinite
from pathlib import Path
from time import monotonic

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QColor, QPalette
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QFrame,
    QLabel, QLineEdit, QMenu, QPushButton, QProgressBar, QScrollArea,
    QGridLayout, QHBoxLayout, QSizePolicy, QSlider, QSpinBox, QSplitter,
    QTabWidget, QToolButton, QVBoxLayout, QWidget,
)

from .backend import CAPTIONS, KINDS, STEPS
from .legacy import PULSA, base_step, joint_targets_deg, pose_targets_mm_deg, pulsa_joint_deltas
from .robot_state import RobotStatePanel
from .scene import RobotScene
from .theme import icon
from .widgets import (
    AXES, CameraPreview, CardDialog, Events, ToolPreview, WrenchPlot, choose_open_file, column,
    confirm, fill_table, frame_snapshot, label, overlay_toggle, panel, probe_lines, row, set_chip,
    status_tone, table,
)


KIND_PAGE = {"arm": "Robot", "tool": "End Effector", "camera": "Cameras",
             "force": "Force / Torque", "conveyor": "Conveyor", "plc": "Diagnostics"}


def default_machine_yaml():
    try:
        from anyplug_device_manager.machine_profile import machine_yaml_path
        return str(machine_yaml_path())
    except ImportError:
        configured = os.environ.get("ANYPLUG_MACHINE_YAML", "").strip()
        return configured or str(Path.home() / ".ros/plugconfig/anyplug.machine.yaml")
MODEL_LABELS = {"flexiv_rizon4": "Rizon 4", "dobot_pulsa7": "PULSA 7", "Estimated TCP wrench": "Estimated wrench"}


def model_label(device):
    return MODEL_LABELS.get(device.model, device.model)


def split(axis, *widgets, sizes=None):
    widget = QSplitter(axis)
    widget.setChildrenCollapsible(False)
    widget.setHandleWidth(7)
    for child in widgets:
        widget.addWidget(child)
    if sizes:
        widget.setSizes(sizes)
    return widget


def scroll(widget):
    container = QScrollArea(widgetResizable=True)
    container.viewport().setObjectName("scrollViewport")
    container.viewport().setAutoFillBackground(True)
    container.setWidget(widget)
    return container


def wrap(layout):
    widget = QWidget()
    widget.setAutoFillBackground(False)
    widget.setLayout(layout)
    return widget


def control_card(title, *items):
    frame = QFrame(objectName="controlCard")
    layout = column(label(title, "section"), *items, spacing=6)
    layout.setContentsMargins(9, 8, 9, 9)
    frame.setLayout(layout)
    return frame


def action(title, callback, name=""):
    widget = QPushButton(title, objectName=name)
    widget.setCursor(Qt.PointingHandCursor)
    widget.clicked.connect(callback)
    return widget


class SpeedConfirmDialog(CardDialog):
    def __init__(self, parent, ratio, current=None):
        super().__init__(parent, "Global speed", "Warning", "warn", 368)
        self.setObjectName("speedConfirmDialog")
        target = label(f"{ratio} %", "speedConfirmValue")
        if current is None or current == ratio:
            values = row(target, None)
        else:
            current_value = label(f"{current} %", "speedConfirmCurrent")
            arrow = label("→", "speedConfirmArrow")
            values = row(current_value, arrow, target, None)
        self.add_layout(values)
        self.add_widget(label("Jogging and playback will use this ratio.", "muted"))
        self.add_widget(label("Confirm the workcell is clear.", "muted"))
        self.set_buttons(("Yes", self.accept), ("No", self.reject))


def confirm_global_speed(parent, ratio):
    current = None
    reader = getattr(getattr(parent, "backend", None), "pulsa_global_speed", None)
    if callable(reader):
        current = reader()
    dialog = SpeedConfirmDialog(parent, ratio, current)
    return dialog.exec_() == QDialog.Accepted


class ManualSpinBox(QSpinBox):
    """Keep wheel scrolling from changing the value; typing and arrows still work."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.setFocusPolicy(Qt.StrongFocus)

    def wheelEvent(self, event):
        event.ignore()


class HintLineEdit(QLineEdit):
    hint = QColor("#6a7c8b")

    def __init__(self, placeholder):
        super().__init__(placeholderText=placeholder)
        self.apply_hint()

    def apply_hint(self):
        palette = self.palette()
        if palette.color(QPalette.PlaceholderText) != self.hint:
            palette.setColor(QPalette.PlaceholderText, self.hint)
            self.setPalette(palette)

    def showEvent(self, event):
        super().showEvent(event)
        self.apply_hint()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() in (QEvent.StyleChange, QEvent.PaletteChange):
            self.apply_hint()


def scene_tools(scene):
    view = QComboBox()
    view.addItems(["Perspective", "Top", "Side"])
    view.currentTextChanged.connect(scene.view)
    layers = QToolButton(text="Layers")
    layers.setCursor(Qt.PointingHandCursor)
    menu = QMenu(layers)
    for name in sorted(scene.layers):
        option = menu.addAction(name)
        option.setCheckable(True)
        option.setChecked(True)
        def select(checked, layer=name):
            scene.layers.add(layer) if checked else scene.layers.discard(layer)
            scene.update()
        option.toggled.connect(select)
    layers.setMenu(menu)
    layers.setPopupMode(QToolButton.InstantPopup)
    return row(view, layers, action("Reset", lambda: scene.view(view.currentText())))


class Page(QWidget):
    def __init__(self, backend, title, caption):
        super().__init__()
        self.backend = backend
        self.title = label(title, "heading")
        self.caption = label(caption, "muted", wrap=True)
        self.layout_ = column(self.title, self.caption, spacing=8)
        self.layout_.setContentsMargins(15, 11, 15, 10)
        self.setLayout(self.layout_)

    def put(self, widget):
        self.layout_.addWidget(widget, 1)


class DevicePage(Page):
    def __init__(self, backend, title, caption, kind, *, manage=True):
        super().__init__(backend, title, caption)
        self.kind = kind
        self.selector = QComboBox()
        self.selector.setMinimumWidth(188)
        self.status = label("Unavailable", "chip")
        self.identity = label("", "muted")
        self.identity.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.identity.setWordWrap(False)
        self.caption.setWordWrap(False)
        self.layout_.removeWidget(self.title)
        self.layout_.removeWidget(self.caption)
        titles = column(self.title, self.caption, spacing=2)
        device = column(row(label("Device", "caption"), self.selector, self.status), self.identity, spacing=3)
        self.layout_.insertLayout(0, row(titles, None, device))
        if manage and getattr(backend, "managed", False) and kind in ("arm", "tool", "camera"):
            from .managed import ManagedDevicePanel

            self.status.hide()

            self.layout_.addWidget(ManagedDevicePanel(backend, self.selector))

    def wire(self):
        self.backend.inventory_changed.connect(self.inventory)
        self.selector.currentIndexChanged.connect(self.device_changed)
        self.backend.changed.connect(self.refresh)
        self.inventory()

    def inventory(self):
        selected = self.selector.currentData()
        self.selector.blockSignals(True)
        self.selector.clear()
        for device in self.backend.profile.devices:
            if device.kind == self.kind:
                self.selector.addItem(f"{device.role}  ·  {model_label(device)}", device.role)
        index = self.selector.findData(selected)
        if index >= 0:
            self.selector.setCurrentIndex(index)
        self.selector.blockSignals(False)
        self.device_changed()

    def device(self):
        selected = self.selector.currentData()
        return next((d for d in self.backend.profile.devices if d.role == selected), None)

    def device_changed(self, *_):
        self.refresh()

    def refresh(self):
        d = self.device()
        status = self.backend.health.get(d.role, "Unavailable") if d else "Unavailable"
        set_chip(self.status, status, status_tone(status))
        self.identity.setText(f"{d.vendor}  /  {model_label(d)}" if d else "No device of this type is configured.")


class Workflow(QWidget):
    def __init__(self, backend, compact=False):
        super().__init__()
        self.backend = backend
        self.compact = compact
        self.progress = QProgressBar(textVisible=True)
        self.progress.setRange(0, len(STEPS)*100)
        self.summary = label("Waiting for task state", "muted", wrap=True)
        self.flow = table(("Step", "State"))
        self.setLayout(column(self.summary, self.progress, *([] if compact else [self.flow])))
        backend.changed.connect(self.refresh)
        self.refresh()

    def refresh(self):
        b = self.backend
        self.summary.setText("Task state unavailable from ROS inventory")
        self.progress.setValue(0)
        if not self.compact and self.isVisible():
            fill_table(self.flow, [(f"{i+1:02d}   {step}", "Pending") for i, step in enumerate(STEPS)])


class Overview(Page):
    def __init__(self, backend, models, navigate, expand):
        super().__init__(backend, "System Overview", "Workcell visualization, device health and cycle execution")
        self.navigate = navigate
        self.scene = RobotScene(models, station=True)
        self.wrist, self.global_camera = CameraPreview(), CameraPreview()
        self.views = QTabWidget()
        self.views.addTab(self.scene, "3D workcell")
        live = getattr(backend, "legacy", False)
        self.views.addTab(self.wrist, "Camera 1" if live else "Wrist camera")
        self.views.addTab(self.global_camera, "Camera 2" if live else "Global camera")
        full = action("", expand)
        full.setIcon(icon("expand"))
        full.setToolTip("Toggle window fullscreen")
        self.views.currentChanged.connect(self.refresh)
        view = panel("Workcell view", self.views, row(scene_tools(self.scene), full))
        self.devices = QWidget(objectName="deviceList")
        self.cards = column(spacing=5)
        self.devices.setLayout(self.cards)
        self.device_entries = {}
        inventory = panel("Devices", scroll(self.devices))
        top = split(Qt.Horizontal, view, inventory, sizes=[820, 285])
        top.setStretchFactor(0, 3)
        top.setStretchFactor(1, 1)

        self.workflow = Workflow(backend, compact=True)
        self.wrench = WrenchPlot(compact=True)
        self.metrics = [label("N/A", "metric") for _ in range(3)]
        metrics = wrap(row(*(column(label(name, "caption"), v) for name, v in zip(
            ("Elapsed", "Cycles", "Peak Fz"), self.metrics))))
        summaries = split(Qt.Horizontal, panel("Task sequence", self.workflow),
                          panel("Force preview  ·  N", self.wrench), panel("Cycle metrics", metrics),
                          sizes=[330, 430, 310])
        log_toggle = QToolButton(text="Hide")
        log_panel = panel("Event log", extra=log_toggle)
        self.events = Events(backend, compact=True)
        log_panel.layout().addWidget(self.events, 1)
        def toggle_log():
            self.events.setVisible(self.events.isHidden())
            log_toggle.setText("Show" if self.events.isHidden() else "Hide")
        log_toggle.clicked.connect(toggle_log)
        self.events.setMinimumHeight(98)
        root = split(Qt.Vertical, top, summaries, log_panel, sizes=[415, 139, 165])
        root.setStretchFactor(0, 5)
        root.setStretchFactor(1, 0)
        root.setStretchFactor(2, 1)
        self.put(root)
        backend.inventory_changed.connect(self.inventory)
        backend.changed.connect(self.refresh)
        self.inventory()

    def inventory(self):
        while self.cards.count():
            item = self.cards.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.device_entries = {}
        for d in self.backend.profile.devices:
            title = KIND_PAGE.get(d.kind, KINDS.get(d.kind, d.kind))
            chip = label("", "chip")
            button = action(model_label(d), lambda checked=False, dev=d: self.navigate(KIND_PAGE.get(dev.kind, "Diagnostics"), dev.role), "deviceCard")
            button.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            button.setMinimumWidth(80)
            button.setToolTip(f"{d.role} · {d.vendor} · {d.model}")
            if title in KIND_PAGE.values():
                button.setIcon(icon(title))
            entry = row(button, chip)
            entry.setStretch(0, 1)
            self.cards.addWidget(wrap(entry))
            self.device_entries[d.role] = chip
        if not self.device_entries:
            empty = ("No devices in the machine YAML" if getattr(self.backend, "legacy", False)
                     else "Waiting for the backend inventory")
            self.cards.addWidget(label(empty, "muted", wrap=True))
        self.cards.addStretch()
        self.refresh()

    def refresh(self, *_):
        b = self.backend
        for role, chip in self.device_entries.items():
            value = b.health.get(role, "Unavailable")
            set_chip(chip, value, status_tone(value))
        if not self.isVisible():
            return
        arm = next((d for d in b.profile.devices if d.kind == "arm"), None)
        if self.views.currentIndex() == 0:
            if getattr(b, "legacy", False):
                b.camera(None, "RGB")
            self.scene.set_state(arm, b.joints.get(arm.role) if arm else None, b.mode, b.line_pos)
        else:
            role = "camera_wrist" if self.views.currentIndex() == 1 else "camera_global"
            camera = next((d for d in b.profile.devices if d.role == role), None)
            preview = self.wrist if self.views.currentIndex() == 1 else self.global_camera
            if getattr(b, "legacy", False):
                role = f"cam_{self.views.currentIndex()-1}"
                camera = next((d for d in b.profile.devices if d.role == role), None)
                preview.present_live(camera, "RGB", b.camera(role, "RGB"))
            else:
                preview.present(camera, "RGB")
        source = b.force_history.get(arm.role, ()) if arm and b.available(arm.role) else ()
        self.wrench.set_samples(source)
        self.metrics[0].setText("N/A")
        self.metrics[1].setText("N/A")
        self.metrics[2].setText(f"{max(abs(x[1][2]) for x in source):.2f} N" if source else "N/A")


class LegacyArmPanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.mode = QComboBox()
        for title, name in (("Cartesian tracking", "pose"), ("Joint tracking", "joint"),
                            ("Free drive", "free")):
            self.mode.addItem(title, name)
        self.buttons = {}
        def control(key, title, payload=None):
            button = action(title, lambda: backend.execute(key, payload() if payload else None))
            self.buttons[key] = button
            return button
        self.flexiv_joint_line = HintLineEdit("j1, j2, j3, j4, j5, j6, j7")
        self.flexiv_joint_line.setToolTip("Seven absolute joint angles in radians, separated by commas or spaces.")
        self.flexiv_pose_line = HintLineEdit("x, y, z, qx, qy, qz, qw")
        self.flexiv_pose_line.setToolTip("TCP pose in metres and a normalized XYZW quaternion.")

        def send_flexiv(key, edit):
            text = edit.text().replace(" ", ",")
            while ",," in text:
                text = text.replace(",,", ",")
            backend.execute(key, text.strip(","))

        def use_flexiv_joints(*_args):
            positions = self.backend.joints.get("arm_main") or ()
            if len(positions) < 7:
                sample = self.backend.readbacks.get("joint")
                positions = sample[1][0] if sample else ()
            if len(positions) < 7:
                return
            self.flexiv_joint_line.setText(", ".join(f"{value:.4f}" for value in positions[:7]))
            self.flexiv_joint_line.selectAll()

        def use_flexiv_pose(*_args):
            flange = getattr(self.backend, "flange", {}).get("arm_main")
            values = flange[2] if flange and len(flange) > 2 else ()
            if len(values) < 7:
                return
            self.flexiv_pose_line.setText(", ".join(f"{value:.4f}" for value in values[:7]))
            self.flexiv_pose_line.selectAll()

        joint_move = action("Move to joints", lambda: send_flexiv("joint", self.flexiv_joint_line), "primary")
        pose_move = action("Move to pose", lambda: send_flexiv("pose", self.flexiv_pose_line), "primary")
        self.buttons["joint"] = joint_move
        self.buttons["pose"] = pose_move
        self.flexiv_maintenance_reply = label("", "muted", wrap=True)
        flexiv_enable = control("flexiv_enable", "Enable robot")
        flexiv_enable.setObjectName("primary")
        flexiv_enable.setToolTip("Enable the Flexiv servos. Available while the robot is disabled.")
        flexiv_disable = control("flexiv_disable", "Disable robot")
        flexiv_disable.setToolTip("Disable the Flexiv servos and lock the joint brakes.")
        self.flexiv_maintenance = control_card(
            "Robot",
            row(flexiv_enable, flexiv_disable),
            self.flexiv_maintenance_reply,
        )
        zero_force = control("zero", "外力清零")
        zero_force.setToolTip("Zero the arm force/torque sensors. Keep the tool unloaded.")
        self.flexiv_mode = control_card(
            "Controller",
            row(self.mode, control("mode", "Apply", self.mode.currentData)),
            zero_force,
        )
        flexiv = column(
            control_card(
                "Joint target · rad",
                self.flexiv_joint_line,
                row(action("Use current", use_flexiv_joints), joint_move),
            ),
            control_card(
                "TCP pose · m, XYZW",
                self.flexiv_pose_line,
                row(action("Use current pose", use_flexiv_pose), pose_move),
            ),
            control("reset", "Reset pose"),
            spacing=8,
        )
        layout = column(spacing=8)
        self.maintenance_reply = label("", "muted", wrap=True)
        enable = control("pulsa_enable", "Enable robot")
        enable.setObjectName("primary")
        enable.setToolTip("Enable the Dobot servos. Available while the robot is disabled.")
        disable = control("pulsa_disable", "Disable robot")
        disable.setToolTip("Disable the Dobot servos and lock the joint brakes.")
        start_drag = control("pulsa_drag", "Start drag")
        start_drag.setToolTip("Enter Dobot drag mode so the arm can be moved by hand. Requires enabled idle.")
        stop_drag = control("pulsa_stop_drag", "Stop drag")
        stop_drag.setToolTip("Leave Dobot drag mode and hold the current pose.")
        self.global_speed = QSpinBox()
        self.global_speed.setRange(1, 100)
        self.global_speed.setValue(20)
        self.global_speed.setSuffix(" %")
        self.global_speed.setMaximumWidth(108)
        self.global_speed.setToolTip("Dobot SpeedFactor. Scales jogging and playback for this TCP/IP session.")

        def set_global_speed(*_args):
            ratio = self.global_speed.value()
            if not confirm_global_speed(self, ratio):
                return
            backend.execute("pulsa_global_speed", (ratio,))

        set_speed = action("Set global speed", set_global_speed)
        set_speed.setToolTip("Sends SpeedFactor after a warning confirmation.")
        self.buttons["pulsa_global_speed"] = set_speed
        self.pulsa_maintenance = control_card(
            "Robot",
            row(enable, disable),
            row(control("pulsa_clear", "Clear alarm")),
            row(start_drag, stop_drag),
            row(label("Global speed", "caption"), None, self.global_speed),
            row(set_speed),
            self.maintenance_reply,
        )
        self.pulsa_maintenance.hide()
        self.flexiv_maintenance.hide()
        self.flexiv_mode.hide()
        layout.addWidget(self.pulsa_maintenance)
        layout.addWidget(self.flexiv_maintenance)
        layout.addWidget(self.flexiv_mode)
        self.step = ManualSpinBox()
        self.step.setRange(1, 50)
        self.step.setValue(10)
        self.step.setSuffix(" mm")
        self.step.setToolTip("Distance of one base-frame MoveL. Type a value or use the arrows.")
        self.nudges = {}
        self.nudge_titles = {}

        def nudge(axis, sign):
            def send(*_args, axis=axis, sign=sign):
                backend.execute("delta", base_step(axis, sign, self.step.value()))
            return send

        for axis, sign, title in (
            ("x", 1, "Forward +x"), ("x", -1, "Back -x"),
            ("y", 1, "Left +y"), ("y", -1, "Right -y"),
            ("z", 1, "Up +z"), ("z", -1, "Down -z"),
        ):
            button = action(title, nudge(axis, sign))
            button.setToolTip("One click sends one base-frame MoveL.")
            button.setEnabled(False)
            self.nudges[(axis, sign)] = button
            self.nudge_titles[(axis, sign)] = title
        self.step_label = label("Base step", "caption")
        layout.addWidget(self.step_label)
        layout.addWidget(self.step)
        layout.addLayout(row(self.nudges[("x", 1)], self.nudges[("x", -1)]))
        layout.addLayout(row(self.nudges[("y", 1)], self.nudges[("y", -1)]))
        layout.addLayout(row(self.nudges[("z", 1)], self.nudges[("z", -1)]))
        self.pose_note = ""
        self.pose_line = HintLineEdit("x, y, z, rx, ry, rz")
        self.pose_line.setToolTip("x, y, z in millimetres and rx, ry, rz in degrees, user=0 tool=0.")
        self.pose_motion = QComboBox()
        self.pose_motion.addItem("MovL", "pulsa_movl")
        self.pose_motion.addItem("MovJ", "pulsa_movj")
        self.pose_motion.setToolTip("MovL keeps a straight flange path. MovJ uses joint motion to the same pose.")
        self.pose_motion.currentIndexChanged.connect(lambda *_: self.refresh())
        self.pose_speed = QSpinBox()
        self.pose_speed.setRange(1, 100)
        self.pose_speed.setValue(10)
        self.pose_speed.setSuffix(" %")
        self.pose_speed.setMaximumWidth(108)
        self.pose_speed_label = label("MovL speed", "caption")
        pose_layout = column(spacing=6)
        pose_layout.addWidget(self.pose_line)
        pose_layout.addLayout(row(label("Motion", "caption"), None, self.pose_motion))
        pose_layout.addLayout(row(self.pose_speed_label, None, self.pose_speed))

        def use_current_pose(*_args):
            flange = getattr(self.backend, "flange", {}).get("arm_main")
            values = flange[2] if flange and len(flange) > 2 else ()
            if len(values) < 6:
                self.pose_note = "No current Pulsa7 flange pose."
                self.refresh()
                return
            x, y, z, rx, ry, rz = values[:6]
            self.pose_line.setText(f"{x:.3f}, {y:.3f}, {z:.3f}, {rx:.3f}, {ry:.3f}, {rz:.3f}")
            self.pose_line.selectAll()
            self.pose_note = ""
            self.refresh()

        def pose_command():
            return self.pose_motion.currentData() or "pulsa_movl"

        def send_pose(*_args):
            try:
                pose = pose_targets_mm_deg(self.pose_line.text())
            except ValueError as error:
                self.pose_note = str(error)
                self.refresh()
                return
            self.pose_note = ""
            self.backend.execute(pose_command(), (self.pose_speed.value(), *pose))

        pose_current = action("Use current pose", use_current_pose)
        pose_move = action("Move to pose", send_pose, "primary")
        self.buttons["pulsa_movl"] = pose_move
        pose_layout.addLayout(row(pose_current, pose_move))

        self.joint_note = ""
        self.joint_line = HintLineEdit("j1, j2, j3, j4, j5, j6")
        self.joint_line.setToolTip("Six absolute joint angles in degrees, separated by commas or spaces.")
        self.joint_speed = QSpinBox()
        self.joint_speed.setRange(1, 100)
        self.joint_speed.setValue(20)
        self.joint_speed.setSuffix(" %")
        self.joint_speed.setMaximumWidth(108)
        self.joint_speed.setToolTip("VelJ ratio sent before the joint move. Lower is slower.")

        def use_current(*_args):
            sample = self.backend.readbacks.get("joint")
            positions = sample[1][0] if sample else ()
            if len(positions) < 6:
                self.joint_note = "No current Pulsa7 joint feedback."
                self.refresh()
                return
            self.joint_line.setText(", ".join(f"{degrees(value):.2f}" for value in positions[:6]))
            self.joint_line.selectAll()
            self.joint_note = ""
            self.refresh()

        def send_joints(*_args):
            sample = self.backend.readbacks.get("joint")
            positions = sample[1][0] if sample else ()
            try:
                deltas = pulsa_joint_deltas(joint_targets_deg(self.joint_line.text()), positions)
            except ValueError as error:
                self.joint_note = str(error)
                self.refresh()
                return
            self.joint_note = ""
            self.backend.execute("pulsa_joints", (self.joint_speed.value(), *deltas))

        current = action("Use current", use_current)
        move = action("Move to angles", send_joints, "primary")
        move.setToolTip("Sends VelJ, then one relative joint move from the current angles to these targets.")
        self.buttons["pulsa_joints"] = move
        joint_layout = column(
            control_card("Cartesian pose", pose_layout),
            control_card(
                "Joint angles",
                self.joint_line,
                row(label("VelJ speed", "caption"), None, self.joint_speed),
                row(current, move),
            ),
            spacing=8,
        )
        self.joint_box = wrap(joint_layout)
        self.flexiv_box = wrap(flexiv)
        self.model_panels = {"flexiv_rizon4": self.flexiv_box, PULSA: self.joint_box}
        for panel in self.model_panels.values():
            panel.setVisible(False)
            layout.addWidget(panel)
        stop = control("stop", "Stop robot")
        stop.setObjectName("stop")
        stop.setMinimumHeight(34)
        layout.addWidget(stop)
        self.info = label("", "muted", wrap=True)
        layout.addWidget(self.info)
        layout.addStretch()
        self.setLayout(layout)
        self.refresh()

    def refresh(self):
        for key, button in self.buttons.items():
            button.setEnabled(self.backend.ready(key))
        step_ready = self.backend.ready("delta")
        model = getattr(self.backend, "arm_model", lambda: "")()
        pulsa = model == PULSA
        self.pulsa_maintenance.setVisible(pulsa)
        self.flexiv_maintenance.setVisible(model == "flexiv_rizon4")
        self.flexiv_mode.setVisible(model == "flexiv_rizon4")
        if pulsa:
            self.maintenance_reply.setText(getattr(self.backend, "pulsa_maintenance_reply", ""))
        elif model == "flexiv_rizon4":
            self.flexiv_maintenance_reply.setText(getattr(self.backend, "flexiv_maintenance_reply", ""))
        self.step_label.setText("Dobot base step · user=0" if pulsa else "Base step")
        for (axis, sign), button in self.nudges.items():
            button.setEnabled(step_ready)
            sign_label = "+" if sign > 0 else "-"
            title = f"{sign_label}{axis}"
            if button.text() != title:
                button.setText(title)
        pose_key = self.pose_motion.currentData() or "pulsa_movl"
        pose_name = "MovJ" if pose_key == "pulsa_movj" else "MovL"
        self.pose_speed_label.setText(f"{pose_name} speed")
        self.pose_speed.setToolTip(f"{pose_name} speed ratio for this pose target. Lower is slower.")
        pose_move = self.buttons["pulsa_movl"]
        pose_move.setEnabled(self.backend.ready(pose_key))
        pose_move.setToolTip(
            "Sends one MovJ to this user-0 / tool-0 pose at the selected speed. Joint motion; the flange path is not a straight line."
            if pose_key == "pulsa_movj" else
            "Sends one MovL to this user-0 / tool-0 pose at the selected speed."
        )
        for name, panel in self.model_panels.items():
            panel.setVisible(name == model)
        notes = [note for note in (self.pose_note, self.joint_note) if note]
        reason = self.backend.arm_control_reason()
        if reason in (
            "Commands go to Pulsa7. Pose targets use MovL or MovJ; base steps use RelMovLUser; joint angles use RelJointMovJ.",
            "Commands go to the legacy ROS services. Review the event log for controller replies.",
        ):
            reason = ""
        text = "\n".join([*notes, reason] if reason else notes)
        self.info.setText(text)
        self.info.setVisible(bool(text))


class Robot(DevicePage):
    def __init__(self, backend, models):
        super().__init__(backend, "Robot", "Joint feedback, flange pose and motion control", "arm")
        self.setObjectName("robotPage")
        self.scene = RobotScene(models)
        self.state_panel = RobotStatePanel(backend)
        state = panel("Robot State", self.state_panel)
        self.legacy_panel = LegacyArmPanel(backend) if getattr(backend, "legacy", False) else None
        control = panel("Robot Control", self.legacy_panel or label("Robot Control unavailable", "muted"))
        state_scroll = scroll(state)
        state_scroll.setMinimumWidth(352)
        control_scroll = scroll(control)
        control_scroll.setMinimumWidth(292)
        self.put(split(Qt.Horizontal, state_scroll, panel("Robot Model", self.scene, scene_tools(self.scene)),
                       control_scroll, sizes=[360, 500, 318]))
        self.wire()

    def showEvent(self, event):
        super().showEvent(event)
        if self.legacy_panel:
            self.backend.robot_state_visible = True

    def hideEvent(self, event):
        super().hideEvent(event)
        if self.legacy_panel:
            self.backend.robot_state_visible = False

    def refresh(self):
        super().refresh()
        if not self.isVisible():
            return
        b, d = self.backend, self.device()
        positions = b.joints.get(d.role, ()) if d and b.available(d.role) else ()
        valid = d and len(positions) == len(d.joint_names) and bool(positions) and all(map(isfinite, positions))
        self.state_panel.refresh(d.role if d else None, positions if valid else None)
        self.scene.set_state(d, positions if valid else None, b.mode)
        if self.legacy_panel:
            self.legacy_panel.refresh()


class Tool(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "End Effector", "Device identity, axis feedback and tool commands", "tool")
        self.info_fields = {}
        self.info_rows = {}
        self.range_tiles = {}
        self.info_fields["model"] = label("—", "toolInfoModel")
        self.info_fields["vendor"] = label("—", "muted")
        self.info_fields["axes"] = label("—", "chip")
        self.info_fields["axes"].setAlignment(Qt.AlignCenter)
        self.info_fields["axes"].setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
        identity = QFrame(objectName="robotStateCard")
        identity.setLayout(column(
            label("Device", "caption"),
            self.info_fields["model"],
            self.info_fields["vendor"],
            self.info_fields["axes"],
            spacing=4,
        ))
        identity.layout().setContentsMargins(10, 8, 10, 10)
        self.info_rows["model"] = (self.info_fields["model"], self.info_fields["model"])
        self.info_rows["vendor"] = (self.info_fields["vendor"], self.info_fields["vendor"])
        self.info_rows["axes"] = (self.info_fields["axes"], self.info_fields["axes"])

        ranges = QHBoxLayout()
        ranges.setContentsMargins(0, 0, 0, 0)
        ranges.setSpacing(8)
        for key, title in (("linear", "Linear range"), ("rotary", "Rotary range")):
            caption = label(title, "caption")
            value = label("—", "toolInfoValue")
            tile = QFrame(objectName="robotStateCard")
            tile.setLayout(column(caption, value, spacing=3))
            tile.layout().setContentsMargins(10, 8, 10, 9)
            ranges.addWidget(tile, 1)
            self.info_fields[key] = value
            self.info_rows[key] = (caption, value)
            self.range_tiles[key] = tile
        motion = QFrame(objectName="robotStateCard")
        motion_layout = column(label("Motion", "caption"), spacing=8)
        motion_layout.addLayout(ranges)
        motion.setLayout(motion_layout)
        motion.layout().setContentsMargins(10, 8, 10, 10)

        connection = QGridLayout()
        connection.setContentsMargins(0, 0, 0, 0)
        connection.setHorizontalSpacing(10)
        connection.setVerticalSpacing(6)
        for index, (key, title) in enumerate((("device_id", "Modbus address"), ("baudrate", "Baud rate"))):
            caption = label(title, "caption")
            value = label("—", "toolInfoValue")
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            connection.addWidget(caption, index, 0)
            connection.addWidget(value, index, 1)
            self.info_fields[key] = value
            self.info_rows[key] = (caption, value)
        port_caption = label("Serial port", "caption")
        self.port_copy = QPushButton("Copy", objectName="robotStateCopy")
        self.port_copy.setCursor(Qt.PointingHandCursor)
        self.port_copy.clicked.connect(self.copy_serial_port)
        port_value = label("—", "toolInfoPort", wrap=True)
        port_value.setTextInteractionFlags(Qt.TextSelectableByMouse)
        connection.addLayout(row(port_caption, None, self.port_copy), 2, 0, 1, 2)
        connection.addWidget(port_value, 3, 0, 1, 2)
        connection.setColumnStretch(1, 1)
        self.info_fields["port"] = port_value
        self.info_rows["port"] = (port_caption, port_value)
        link = QFrame(objectName="robotStateCard")
        link_layout = column(label("Connection", "caption"), spacing=8)
        link_layout.addLayout(connection)
        link.setLayout(link_layout)
        link.layout().setContentsMargins(10, 8, 10, 10)

        self.info_panel = QWidget(objectName="toolInfo")
        self.info_panel.setLayout(column(identity, motion, link, None, spacing=8))
        self.motion = QProgressBar()
        self.motion.setRange(0, 100)
        self.motion.setFormat("%p%")
        self.value = label("Readback unavailable", "metric")
        self.preview = ToolPreview()
        self.open = action("Open", lambda: self.command(0))
        self.close_ = action("Close", lambda: self.command(1), "primary")
        self.target = QSlider(Qt.Horizontal)
        self.target.setRange(0, 100)
        self.apply_ = action("Apply target", lambda: self.command(self.target.value()/100))
        self.reason = label("", "muted", wrap=True)
        self.axes = label("Axis feedback unavailable", "mono", wrap=True)
        self.feedback = {}
        feedback = QGridLayout()
        feedback.setContentsMargins(0, 0, 0, 0)
        feedback.setHorizontalSpacing(12)
        feedback.setVerticalSpacing(4)
        for index, (key, title) in enumerate((
                ("position", "Position"), ("rotation", "Rotation"), ("status", "Status"),
                ("grip", "Grip force / speed"), ("rotate", "Rotation force / speed"))):
            value = label("—", "mono")
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            feedback.addWidget(label(title, "caption"), index, 0)
            feedback.addWidget(value, index, 1)
            self.feedback[key] = value
        self.feedback_panel = QWidget()
        self.feedback_panel.setLayout(feedback)
        self.line_target = QSpinBox()
        self.line_target.setRange(0, 1000)
        self.rot_target = QSpinBox()
        self.rot_target.setRange(-90, 270)
        self.rot_target.setSuffix("°")
        self.rot_target.setValue(90)
        self.move_line = action("Move linear axis", lambda: self.axis("line", self.line_target.value()), "primary")
        self.move_rotation = action("Move rotary axis", lambda: self.axis("rotation", self.rot_target.value()), "primary")
        self.stop_rotation = action("Stop rotation", lambda: self.axis("stop_rotation", 0), "stop")
        self.linear_presets = [action(str(value), lambda checked=False, target=value: self.axis("line", target))
                               for value in (0, 300, 950)]
        self.rot_presets = [action(f"{value}°", lambda checked=False, target=value: self.axis("rotation", target))
                            for value in (-90, 0, 90, 180)]
        self.axis_controls = wrap(column(label("Linear axis · raw units", "caption"), row(*self.linear_presets),
                                         row(self.line_target, self.move_line),
                                         label("Rotary axis · degrees", "caption"), row(*self.rot_presets),
                                         row(self.rot_target, self.move_rotation), self.stop_rotation))
        self.maintenance = wrap(row(action("Initialize", lambda: backend.execute("tool_init")),
                                    action("Clear alarm", lambda: backend.execute("tool_clear"))))
        self.maintenance.setVisible(getattr(backend, "legacy", False))
        if not getattr(backend, "legacy", False):
            self.maintenance.setEnabled(False)
        readback = column(self.value, self.feedback_panel, self.axes)
        readback.addWidget(self.preview, 1)
        readback.addWidget(self.motion)
        readback.addWidget(label("TCP / payload: N/A", "muted"))
        self.put(split(Qt.Horizontal,
                       panel("Tool Information", wrap(column(self.info_panel, None))),
                       panel("Tool State", wrap(readback)),
                       scroll(panel("Tool Control", wrap(column(row(self.open, self.close_), self.target, self.apply_,
                                                                    self.axis_controls, self.maintenance,
                                                                    self.reason, None)))),
                       sizes=[300, 410, 285]))
        self.wire()

    @staticmethod
    def _force_speed(force, speed):
        if force is None or speed is None:
            return "—"
        return f"{int(force)} / {int(speed)} %"

    @staticmethod
    def _tool_config(backend, device):
        finder = getattr(backend, "managed_device", None)
        managed = finder(device.role) if finder and device else None
        profile = (managed or {}).get("active") or (managed or {}).get("saved") or {}
        config = dict(profile.get("configuration") or {})
        if config:
            return config
        spec = getattr(backend, "site_profiles", {}).get(device.role) if device else None
        return dict((spec or {}).get("configuration") or {})

    def _set_info_row(self, key, visible, text="—"):
        caption, value = self.info_rows[key]
        caption.setVisible(visible)
        value.setVisible(visible)
        tile = self.range_tiles.get(key)
        if tile is not None:
            tile.setVisible(visible)
        if visible:
            value.setText(text)
            if key == "axes":
                set_chip(value, text, "cyan" if text != "—" else "")
            if key == "port":
                wrapped = text
                for mark in ("/", "_", "-"):
                    wrapped = wrapped.replace(mark, mark + "\u200b")
                value.setText(wrapped if text != "—" else text)
                value.setToolTip(text if text != "—" else "")
                self.port_copy.setEnabled(text not in ("", "—"))

    def copy_serial_port(self):
        text = self.info_fields["port"].toolTip().strip() or self.info_fields["port"].text().replace("\u200b", "").strip()
        if not text or text == "—":
            return
        QApplication.clipboard().setText(text)
        self.port_copy.setText("Copied")
        self.port_copy.setProperty("copied", True)
        self.port_copy.style().unpolish(self.port_copy)
        self.port_copy.style().polish(self.port_copy)
        QTimer.singleShot(900, self._reset_port_copy)

    def _reset_port_copy(self):
        self.port_copy.setText("Copy")
        self.port_copy.setProperty("copied", False)
        self.port_copy.style().unpolish(self.port_copy)
        self.port_copy.style().polish(self.port_copy)

    def axis(self, axis, value):
        d, b = self.device(), self.backend
        if d is None:
            return
        if getattr(b, "legacy", False):
            b.execute("rgi_stop" if axis == "stop_rotation" else "rgi", (axis, value))

    def command(self, value):
        return

    def refresh(self):
        super().refresh()
        b, d = self.backend, self.device()
        features = ("electric", "pneumatic", "vacuum", "linear_axis", "rotation_axis")
        value = b.tool_position.get(d.role) if d else None
        linear = bool(d and b.supports(d.role, "linear_axis"))
        rotary = bool(d and b.supports(d.role, "rotation_axis"))
        axes = []
        if linear:
            axes.append("Linear")
        if rotary:
            axes.append("Rotary")
        if d and b.supports(d.role, "electric"):
            axes.append("Electric")
        if d and b.supports(d.role, "pneumatic"):
            axes.append("Pneumatic")
        if d and b.supports(d.role, "vacuum"):
            axes.append("Vacuum")
        config = self._tool_config(b, d) if d else {}
        port = str(config.get("port") or "").strip()
        self._set_info_row("model", True, model_label(d) if d else "—")
        self._set_info_row("vendor", True, d.vendor if d else "—")
        self._set_info_row("axes", True, " + ".join(axes) if axes else "—")
        self._set_info_row("linear", linear, "0–1000")
        self._set_info_row("rotary", rotary, "−90°–270°")
        self._set_info_row("port", True, port or "—")
        self._set_info_row("device_id", "device_id" in config, str(config.get("device_id", "—")))
        self._set_info_row("baudrate", "baudrate" in config, str(config.get("baudrate", "—")))
        if value is None or not b.available(d.role):
            self.value.setText("Readback unavailable")
            self.motion.setValue(0)
        else:
            self.value.setText(f"{value:.0%}")
            self.motion.setValue(round(value*100))
        axes = b.tool_axes.get(d.role) if d else None
        status = getattr(b, "tool_status", {}).get(d.role) if d else None
        dual = bool(d and b.supports(d.role, "linear_axis") and b.supports(d.role, "rotation_axis"))
        self.axis_controls.setVisible(dual)
        self.axes.setVisible(False)
        self.feedback_panel.setVisible(bool(d and b.available(d.role) and (axes or status)))
        if axes:
            self.feedback["position"].setText(f"{axes[0]:.0f}")
            self.feedback["rotation"].setText(f"{axes[1]:.1f}°")
        else:
            self.feedback["position"].setText("—")
            self.feedback["rotation"].setText("—")
        if status:
            if status.get("alarm"):
                text = f"Alarm ({status['alarm']})"
            elif status.get("ready"):
                text = "Ready"
            elif status.get("busy"):
                text = "Busy"
            else:
                text = status.get("note") or "—"
            self.feedback["status"].setText(text)
            grip = self._force_speed(status.get("force"), status.get("speed"))
            rotate = self._force_speed(status.get("rot_force"), status.get("rot_speed"))
            self.feedback["grip"].setText(grip)
            self.feedback["rotate"].setText(rotate)
        else:
            for key in ("status", "grip", "rotate"):
                self.feedback[key].setText("—")
        legacy = getattr(b, "legacy", False)
        axis_ready = b.ready("rgi") if legacy else False
        for button in (self.move_line, self.move_rotation, *self.linear_presets, *self.rot_presets):
            button.setEnabled(axis_ready)
        self.stop_rotation.setEnabled(b.ready("rgi_stop") if legacy else False)
        if legacy:
            for button, key in zip(self.maintenance.findChildren(QPushButton), ("tool_init", "tool_clear")):
                button.setEnabled(b.ready(key))
        kind = next((name for name in features[:3] if d and b.supports(d.role, name)), "rgi" if dual else "")
        diagram = (1 - axes[0]/1000.) if axes else value
        rotation = axes[1] if axes and rotary else None
        self.preview.update_tool(kind, diagram if d and b.available(d.role) else None, rotation)
        vacuum = kind == "vacuum"
        self.open.setText("Vacuum off" if vacuum else "Open")
        self.close_.setText("Vacuum on" if vacuum else "Close")
        for button in (self.open, self.close_):
            button.setVisible(not dual)
            button.setEnabled(False)
        for widget in (self.target, self.apply_):
            widget.setVisible(bool(d and not dual and b.supports(d.role, "electric")))
            widget.setEnabled(False)
        if legacy:
            detail = (getattr(b, "control_setup_message", "") if getattr(b, "control_role", None) == "tool_main" else "")
            self.reason.setText("See the event log for command results" if axis_ready else
                                detail or "Tool control requires fresh feedback, a ready service and an idle task")
        else:
            self.reason.setText("Control unavailable")


class Cameras(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "Cameras", "Select an image stream and inspect camera capabilities", "camera")
        self.preview = CameraPreview(inspect=True)
        self.preview.on_inspect = self.refresh_probe
        self.tabs = QTabWidget()
        self.streams = ("RGB", "Depth", "Point cloud")
        for name in self.streams:
            self.tabs.addTab(QWidget(), name)
        self.tabs.setMaximumHeight(39)
        self.tabs.currentChanged.connect(self.refresh)
        self.center = overlay_toggle("Center", "centerToggle", "#22d3ee")
        self.probe = overlay_toggle("Probe", "probeToggle", "#ff3b30")
        self.center.toggled.connect(self.inspect_changed)
        self.probe.toggled.connect(self.inspect_changed)
        self.overlay = QCheckBox("Detection overlay", checked=True)
        self.overlay.setVisible(not getattr(backend, "legacy", False))
        self.overlay.toggled.connect(self.overlay_changed)
        self.fields = {}
        self.stream_chips = {}
        self.detail = label("", "muted", wrap=True)
        self.detail.hide()
        toggles = QFrame(objectName="overlayToggles")
        divider = QFrame(objectName="overlayDivider")
        divider.setFixedWidth(1)
        toggle_row = row(self.center, divider, self.probe, spacing=0)
        toggle_row.setContentsMargins(1, 1, 1, 1)
        toggles.setLayout(toggle_row)
        toggles.setFixedHeight(32)
        toggles.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
        tools = row(toggles, self.overlay, spacing=10)
        self.put(split(Qt.Horizontal, panel("Camera View", wrap(column(self.tabs, self.preview)), tools),
                       panel("Stream Properties", self._properties_panel()), sizes=[680, 380]))
        self.wire()

    def _property_card(self, title, *items):
        card = QFrame(objectName="robotStateCard")
        card.setLayout(column(label(title, "caption"), *items, spacing=6))
        card.layout().setContentsMargins(10, 8, 10, 10)
        return card

    def _property_row(self, key, title, value_name="cameraInfoValue"):
        caption = label(title, "caption")
        caption.setMinimumWidth(78)
        value = label("—", value_name, wrap=True)
        value.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self.fields[key] = value
        line = row(caption, value)
        line.setStretch(1, 1)
        return line

    def _properties_panel(self):
        self.fields["model"] = label("—", "cameraInfoModel", wrap=True)
        self.fields["vendor"] = label("—", "muted", wrap=True)
        self.fields["status"] = label("Unavailable", "chip")
        status_caption = label("Status", "caption")
        status_caption.setMinimumWidth(78)
        self.fields["status"].setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
        identity = self._property_card(
            "Camera",
            self.fields["model"],
            self.fields["vendor"],
            row(status_caption, self.fields["status"], None),
            self._property_row("role", "Role"),
            self._property_row("driver", "Driver"),
        )
        chips = column(spacing=6)
        for key, title in (("rgb", "RGB"), ("depth", "Depth"), ("point_cloud", "Point cloud")):
            chip = label(title, "chip")
            chip.setAlignment(Qt.AlignCenter)
            chip.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
            self.stream_chips[key] = chip
            chips.addWidget(chip)
        streams = self._property_card("Streams", chips)
        self.topic_copy = QPushButton("Copy", objectName="robotStateCopy")
        self.topic_copy.setCursor(Qt.PointingHandCursor)
        self.topic_copy.clicked.connect(self.copy_topic)
        topic_caption = label("Topic", "caption")
        active = self._property_card(
            "Active Stream",
            self._property_row("stream", "Stream"),
            self._property_row("link", "Link"),
            row(topic_caption, None, self.topic_copy),
            self.fields.setdefault("topic", label("—", "cameraInfoTopic", wrap=True)),
            self._property_row("type", "Message"),
            self._property_row("resolution", "Resolution"),
            self._property_row("encoding", "Encoding"),
            self._property_row("layout", "Layout"),
            self._property_row("frame", "Frame"),
            self._property_row("points", "Points"),
            self._property_row("fields", "Fields"),
            self._property_row("age", "Age"),
        )
        probe = self._property_card(
            "Probe",
            self._property_row("probe_pixel", "Pixel"),
            self._property_row("probe_value", "Sample"),
        )
        body = QWidget(objectName="cameraInfo")
        body.setAutoFillBackground(True)
        body.setLayout(column(identity, streams, active, probe, self.detail, None, spacing=8))
        return scroll(body)

    def overlay_changed(self, enabled):
        self.preview.overlay = enabled
        self.preview.update()

    def inspect_changed(self, *_):
        self.preview.show_center = self.center.isChecked()
        self.preview.show_probe = self.probe.isChecked()
        if not self.preview.show_probe:
            self.preview._hover = None
        self.preview.setCursor(Qt.CrossCursor if self.preview.show_probe else Qt.ArrowCursor)
        self.center._sync_dot()
        self.probe._sync_dot()
        self.preview.update()
        self.refresh_probe()

    def copy_topic(self):
        text = self.fields["topic"].toolTip().strip() or self.fields["topic"].text().replace("\u200b", "").strip()
        if not text or text == "—":
            return
        QApplication.clipboard().setText(text)
        self.topic_copy.setText("Copied")
        self.topic_copy.setProperty("copied", True)
        self.topic_copy.style().unpolish(self.topic_copy)
        self.topic_copy.style().polish(self.topic_copy)
        QTimer.singleShot(900, self._reset_topic_copy)

    def _reset_topic_copy(self):
        self.topic_copy.setText("Copy")
        self.topic_copy.setProperty("copied", False)
        self.topic_copy.style().unpolish(self.topic_copy)
        self.topic_copy.style().polish(self.topic_copy)

    def _set_field(self, key, text, tip=""):
        widget = self.fields[key]
        widget.setText(text)
        widget.setToolTip(tip or (text if text not in ("", "—") else ""))

    def refresh_probe(self):
        hover = self.preview._hover if self.preview.show_probe else None
        if not hover:
            self._set_field("probe_pixel", "—")
            self._set_field("probe_value", "—")
            return
        lines = probe_lines(self.preview.stream, hover)
        self._set_field("probe_pixel", lines[0])
        self._set_field("probe_value", "   ".join(lines[1:]))

    def refresh(self, *_):
        super().refresh()
        b, d = self.backend, self.device()
        features = ("rgb", "depth", "point_cloud")
        for index, capability in enumerate(features):
            self.tabs.setTabEnabled(index, bool(d and d.capability(capability) == "Supported"))
        index = self.tabs.currentIndex()
        if index > 0 and not self.tabs.isTabEnabled(index) and self.tabs.isTabEnabled(0):
            self.tabs.setCurrentIndex(0)
            index = 0
        live = getattr(b, "legacy", False)
        stream = self.streams[max(0, index)]
        self.center.setEnabled(stream == "RGB")
        self.center._sync_dot()
        source = b.camera_sources.get(d.role, {}).get(stream) if d and live else None
        frame = b.camera(d.role if d else None, stream) if live else None
        if self.isVisible():
            if live:
                self.preview.present_live(d, stream, frame)
            else:
                self.preview.present(d, stream)
        snapshot = frame_snapshot(frame, stream, self.preview._image)
        status = b.health.get(d.role, "Unavailable") if d else "Unavailable"
        topic = source[0] if source else ""
        wrapped = topic
        for mark in ("/", "_", "-"):
            wrapped = wrapped.replace(mark, mark + "\u200b")
        link = "Live" if frame is not None else ("Waiting for frames" if source else (
            "Waiting for camera driver" if live else "Frame stream unavailable"))
        latest = getattr(b, "latest_frame", None)
        age = "—"
        if latest and d and latest[0] == (d.role, stream):
            age = f"{max(0., monotonic() - latest[1]):.2f} s"
        self.fields["model"].setText(model_label(d) if d else "No configured camera")
        self.fields["vendor"].setText(f"{d.vendor}  ·  {d.role}" if d else "—")
        set_chip(self.fields["status"], status, status_tone(status))
        self._set_field("role", d.role if d else "—")
        self._set_field("driver", d.driver if d else "—")
        for key, capability in zip(features, ("RGB stream", "Depth stream", "Point cloud")):
            supported = bool(d and d.capability(key) == "Supported")
            set_chip(self.stream_chips[key], capability if supported else f"{capability} unavailable",
                     "good" if supported else "")
        self._set_field("stream", stream)
        self._set_field("link", link)
        self.fields["topic"].setText(wrapped or "—")
        self.fields["topic"].setToolTip(topic)
        self.topic_copy.setEnabled(bool(topic))
        self._set_field("type", source[1] if source else "—")
        self._set_field("resolution", snapshot["resolution"])
        self._set_field("encoding", snapshot["encoding"])
        self._set_field("layout", snapshot["layout"])
        self._set_field("frame", snapshot["frame"])
        self._set_field("points", snapshot["points"] if stream == "Point cloud" else "—")
        self._set_field("fields", snapshot["fields"] if stream == "Point cloud" else "—")
        self._set_field("age", age)
        summary = []
        if d:
            summary.extend((d.role, d.vendor, model_label(d), status, stream, link, topic or "Waiting for camera driver"))
            summary.extend(f"{CAPTIONS[c]}  ·  {d.capability(c)}" for c in features)
        else:
            summary.append("No configured camera")
        self.detail.setText("\n".join(summary))
        self.refresh_probe()


class Force(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "Force / Torque", "Monitor live six-axis feedback from the selected robot",
                         "arm", manage=False)
        self.force, self.torque = WrenchPlot(), WrenchPlot(torque=True)
        self.values = table(("Axis", "Latest", "Unit"))
        self.source = label("", "muted", wrap=True)
        toolbar = row()
        for index, axis in enumerate(AXES):
            check = QCheckBox(axis, checked=True)
            check.toggled.connect(lambda visible, i=index: self.toggle(i, visible))
            toolbar.addWidget(check)
        self.fields = (self.force, self.torque)
        self.put(split(Qt.Horizontal, wrap(column(panel("Force · N", self.force), panel("Torque · N·m", self.torque))),
                       panel("Wrench readback", wrap(column(self.source, toolbar, self.values))), sizes=[710, 325]))
        self.wire()

    def toggle(self, axis, visible):
        plot = self.fields[axis//3]
        plot.axes.add(axis) if visible else plot.axes.discard(axis)
        plot.update()

    def refresh(self):
        super().refresh()
        d, b = self.device(), self.backend
        history = b.force_history.get(d.role, ()) if d and b.available(d.role) else ()
        self.source.setText(b.arm_readback(d.role).wrench_source if history else "Waiting for six-axis feedback")
        if self.isVisible():
            for plot in self.fields:
                plot.set_samples(history)
            fill_table(self.values, [(axis, f"{history[-1][1][i]:.3f}" if history else "N/A", "N" if i < 3 else "N·m")
                                     for i, axis in enumerate(AXES)])


class Conveyor(DevicePage):
    def __init__(self, backend, models):
        super().__init__(backend, "Conveyor", "Upper and lower line motion and encoder readback", "conveyor")
        self.scene = RobotScene(models, station=True)
        self.readback = table(("Signal", "Value"))
        self.put(split(Qt.Horizontal, panel("Synchronized workcell", self.scene, scene_tools(self.scene)),
                       panel("Line status", self.readback),
                       sizes=[700, 330]))
        self.wire()

    def refresh(self):
        super().refresh()
        if not self.isVisible():
            return
        b = self.backend
        arm = next((part for part in b.profile.devices if part.kind == "arm"), None)
        self.scene.set_state(arm, b.joints.get(arm.role) if arm else None, b.mode, b.line_pos)
        fill_table(self.readback, [
            ("Line state", "N/A"),
            ("Encoder position", "N/A"),
            ("Line speed", "N/A"),
            ("Synchronization error", "N/A"),
            ("PLC interlock", "N/A"),
        ])


class TaskPanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.catalog = None
        self.selector = QComboBox()
        self.info = label("", "muted", wrap=True)
        self.info.setTextFormat(Qt.PlainText)
        self.dpi_info = label("", "muted", wrap=True)
        self.dpi_info.setTextFormat(Qt.PlainText)
        self.dpi_info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.run = action("Start task", self.start, "primary")
        self.cancel = action("Cancel task", backend.cancel_task, "stop")
        selection = wrap(column(label("Behavior tree", "caption"), self.selector,
                                row(self.run, self.cancel, None), None))
        self.setLayout(column(split(Qt.Horizontal, panel("Task selection", selection),
                                    panel("Execution", wrap(column(self.info, self.dpi_info, None))), sizes=[320, 620])))
        self.selector.currentIndexChanged.connect(self.refresh)
        backend.changed.connect(self.refresh)
        self.refresh()

    def start(self):
        task_id = self.selector.currentData()
        if task_id is None or not self.backend.task_ready():
            return
        prompt = f"Start {self.selector.currentText()}?"
        if task_id in ("DPI_S1_Live", "DPI_S2_Live"):
            prompt += ("\nThe configured S1 start move can run BEFORE socket detection (User 0 / Tool 0)."
                       "\nConfirm the plug is disengaged and the entire configured arm path is clear, including joint motion.")
        if task_id == "DPI_S2_Live":
            prompt += ("\nReal motion: S1 approach, fine alignment and up to 1.5 mm nominal PE entry."
                       "\nStop and secure the conveyor before entry. Verify the grip, Tool 0,"
                       " socket orientation, clear workspace and hardware stop."
                       "\nNo force verification or automatic withdrawal.")
        elif task_id == "DPI_S1_Live":
            prompt += "\nReal PULSA 7 motion. Verify the tool, target, clear workspace and stop device."
        elif not task_id.startswith("DPI_"):
            prompt += " Confirm the workcell is ready."
        if confirm(self, "Confirm task start", prompt):
            self.backend.start_task(task_id)

    def refresh(self):
        b = self.backend
        catalog = b.task_catalog()
        if catalog != self.catalog:
            previous = self.selector.currentData()
            self.catalog = catalog
            self.selector.blockSignals(True)
            self.selector.clear()
            for task_id in catalog:
                labels = {
                    "DPI_Main": "DPI Main · S1 → S2 → S3 [SIM]",
                    "DPI_S1": "DPI-S1 · Tracking & coarse approach [SIM]",
                    "DPI_S2": "DPI-S2 · Alignment & shallow entry [SIM]",
                    "DPI_S3": "DPI-S3 · Full insertion [SIM]",
                    "DPI_S2_Live": "DPI-S2 · S1 + shallow entry [LIVE MOTION]",
                    "DPI_S1_Live": "DPI-S1 · PULSA 7 [LIVE MOTION]",
                }
                self.selector.addItem(labels.get(task_id, task_id), task_id)
            index = self.selector.findData(previous)
            if index >= 0:
                self.selector.setCurrentIndex(index)
            self.selector.blockSignals(False)
        busy = b.task_busy()
        self.selector.setEnabled(bool(catalog) and not busy)
        self.run.setEnabled(self.selector.currentData() is not None and b.task_ready())
        self.cancel.setEnabled(b.controls and b.task_available() and busy)
        if not b.task_available():
            detail = "Task server unavailable"
        elif not catalog:
            detail = "No tasks registered"
        elif not b.controls:
            detail = "Task execution requires a control session"
        elif busy:
            detail = b.task_message if b.task_active else "A task is running"
        else:
            detail = b.task_message or ("Ready" if b.task_ready() else "Waiting for the task server to become idle")
        self.info.setText(detail)
        live_id = self.selector.currentData()
        live = live_id in ("DPI_S1_Live", "DPI_S2_Live")
        self.dpi_info.setVisible(live)
        if live:
            sample = getattr(b, "incoming", {}).get("dpi_status")
            if not sample or monotonic() - sample[0] > 1.:
                self.dpi_info.setText("DPI controller · No recent status")
            else:
                stage, active, state, report = sample[1]
                heading = "Live" if active else "Last run"
                text = f"{heading} · DPI-S{stage} · {state}" if stage else "DPI controller · Idle"
                if report and report not in detail:
                    text += "\n" + report
                self.dpi_info.setText(text)


class Tasks(Page):
    def __init__(self, backend):
        super().__init__(backend, "Tasks", "Workcell task execution")
        self.task_panel = TaskPanel(backend) if getattr(backend, "legacy", False) else None
        if self.task_panel is not None:
            self.put(self.task_panel)
            return
        self.put(label("Task execution unavailable", "muted"))

    def refresh(self):
        if self.task_panel is not None:
            self.task_panel.refresh()


class Calibration(Page):
    def __init__(self, backend):
        super().__init__(backend, "Calibration", "Hand-eye and TCP calibration for the workcell arm and cameras")
        self.handeye = self.tcp = self.tabs = None
        if getattr(backend, "legacy", False):
            from .handeye import HandEyePanel
            from .tcp import TcpPanel

            self.handeye = HandEyePanel(backend)
            self.tcp = TcpPanel(backend)
            self.tabs = QTabWidget()
            self.tabs.addTab(self.handeye, "Hand-eye")
            self.tabs.addTab(self.tcp, "TCP")
            self.tabs.currentChanged.connect(self._tab)
            self.put(self.tabs)
            return
        self.put(label("Calibration unavailable", "muted"))

    def _tab(self, index):
        if self.tcp is not None:
            self.tcp.activate(self.isVisible() and index == 1)

    def showEvent(self, event):
        super().showEvent(event)
        if self.tcp is not None:
            self.tcp.activate(self.tabs.currentIndex() == 1)

    def hideEvent(self, event):
        super().hideEvent(event)
        if self.tcp is not None:
            self.tcp.activate(False)

    def refresh(self):
        if self.handeye is not None:
            self.handeye.refresh()
        if self.tcp is not None:
            self.tcp.refresh()


class Diagnostics(Page):
    def __init__(self, backend):
        super().__init__(backend, "Diagnostics", "Device health, status freshness and event trace")
        self.devices = table(("Device", "Health"))
        self.metrics = table(("Signal", "Value"))
        health = split(Qt.Horizontal, panel("Device health", self.devices), panel("Backend telemetry", self.metrics),
                       sizes=[520, 420])
        self.events = Events(backend)
        self.put(split(Qt.Vertical, health, panel("Events", self.events), sizes=[285, 340]))
        backend.changed.connect(self.refresh)
        backend.inventory_changed.connect(self.refresh)
        self.refresh()

    def refresh(self):
        if not self.isVisible():
            return
        b = self.backend
        fill_table(self.devices, [(d.role, b.health.get(d.role, "Unknown")) for d in b.profile.devices])
        age = b.age()
        faults = sum(status in ("Offline", "Fault", "Stale") for status in b.health.values())
        fill_table(self.metrics, [
            ("State", b.state), ("Local receipt age", f"{age*1000:.0f} ms" if age is not None else "N/A"),
            ("Active device issues", faults), ("Control loop", "N/A"), ("Network latency", "N/A"),
        ])


class Settings(Page):
    def __init__(self, backend):
        super().__init__(backend, "Settings", "Inspect workcell bindings and manage device profiles")
        self.workcell = label("Waiting for workcell", "metric")
        self.devices = table(("Role", "Type", "Vendor", "Model", "Capabilities"))
        self.open = action("Import machine YAML", self.open_profile)
        self.machine_path = QLineEdit(default_machine_yaml())
        self.machine_path.setPlaceholderText("Path to machine YAML")
        self.machine_path.returnPressed.connect(self.open_profile)
        self.browse = action("Browse…", self.browse_machine_file)
        self.import_notice = label("Import saves the configuration without starting drivers.", "muted", wrap=True)
        self.manager_notice = label("", "muted", wrap=True)
        backend.manager_reply.connect(self.machine_import_reply)
        self.workcell.hide()
        path_row = row(self.machine_path, self.browse, self.open)
        path_row.setStretch(0, 1)
        profile_controls = column(path_row, self.manager_notice, self.import_notice)
        top = panel("Machine configuration", wrap(profile_controls))
        self.map = table(("Role", "Parent frame", "Binding"))
        tabs = QTabWidget()
        tabs.addTab(self.devices, "Device bindings")
        tabs.addTab(self.map, "Topology")
        self.mode = label("", "muted", wrap=True)
        tabs.addTab(panel("Runtime", self.mode), "Runtime")
        body = column(top)
        body.addWidget(tabs, 1)
        self.put(wrap(body))
        backend.inventory_changed.connect(self.inventory)
        backend.changed.connect(self.refresh)
        self.inventory()

    def inventory(self):
        b = self.backend
        self.workcell.setText(b.profile.id)
        fill_table(self.devices, [
            (d.role, KINDS.get(d.kind, d.kind), d.vendor, model_label(d),
             ", ".join(CAPTIONS.get(name, name) for name, state in d.capabilities if state == "Supported") or "Unknown")
            for d in b.profile.devices
        ])
        fill_table(self.map, [(d.role, "N/A", model_label(d)) for d in b.profile.devices])
        self.refresh()

    def refresh(self):
        b = self.backend
        connected = b.manager_connected()
        self.open.setEnabled(connected and not b.manager_busy)
        self.manager_notice.setText("Waiting for Device Manager status or service. Check ./help/start.sh and the ROS domain."
                                    if not connected else "Device Manager connected · request in progress"
                                    if b.manager_busy else "Device Manager connected")
        if getattr(b, "manager_conflict", False):
            self.manager_notice.setText("Device Manager Conflict · Multiple managers detected in this ROS domain.")
        self.mode.setText("Driver lifecycle is handled by the background Device Manager.")

    def machine_import_reply(self, role, operation, accepted, message):
        if operation != "import":
            return
        self.import_notice.setText(("Import complete · " if accepted else "Import failed · ") + message)

    def browse_machine_file(self):
        path = choose_open_file(self, "Load machine YAML", self.machine_path.text(), "YAML (*.yaml *.yml)")
        if path:
            self.machine_path.setText(path)
            self.import_notice.setText("File selected. Click Import machine YAML to save its device settings.")

    def open_profile(self):
        backend = self.backend
        path = self.machine_path.text().strip()
        if not path:
            self.import_notice.setText("Import failed · Enter a machine YAML path or use Browse.")
            return
        try:
            with Path(path).expanduser().open("rb") as file:
                buffer = file.read(60_001)
            if len(buffer) > 60_000:
                raise ValueError("The machine file exceeds 60 kB")
            content = buffer.decode("utf-8")
            accepted = backend.request_manager("", "import", configuration=content)
            self.import_notice.setText("Importing machine YAML…" if accepted else
                                       "Import failed · Device Manager unavailable or busy")
        except (OSError, ValueError) as error:
            self.import_notice.setText(f"Import failed · {error}")
