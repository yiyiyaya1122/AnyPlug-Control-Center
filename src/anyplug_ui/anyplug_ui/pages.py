from math import degrees, isfinite
from pathlib import Path

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont, QTextOption
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QFrame, QGridLayout,
    QHeaderView, QLineEdit, QMenu, QMessageBox, QPlainTextEdit, QPushButton, QProgressBar, QScrollArea,
    QSizePolicy, QSlider, QSpinBox, QSplitter,
    QTabWidget, QToolButton, QVBoxLayout, QWidget,
)

from .backend import CAPTIONS, KINDS, STEPS, save_profile
from .legacy import PULSA, PULSA_MODES, base_step, joint_targets_deg, pulsa_joint_deltas
from .scene import RobotScene
from .theme import icon
from .widgets import (
    AXES, CameraPreview, Events, ToolPreview, WrenchPlot, column, fill_table, label, panel, row,
    set_chip, status_tone, table,
)


KIND_PAGE = {"arm": "Robot", "tool": "End effector", "camera": "Cameras",
             "force": "Force / Torque", "conveyor": "Conveyor", "plc": "Diagnostics"}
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
    container.setWidget(widget)
    return container


def wrap(layout):
    widget = QWidget()
    widget.setLayout(layout)
    return widget


def action(title, callback, name=""):
    widget = QPushButton(title, objectName=name)
    widget.clicked.connect(callback)
    return widget


def scene_tools(scene):
    view = QComboBox()
    view.addItems(["Perspective", "Top", "Side"])
    view.currentTextChanged.connect(scene.view)
    layers = QToolButton(text="Layers")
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
    def __init__(self, backend, title, caption, kind):
        super().__init__(backend, title, caption)
        self.kind = kind
        self.selector = QComboBox()
        self.status = label("Unavailable", "chip")
        self.identity = label("", "muted", wrap=True)
        self.layout_.addLayout(row(label("Device", "caption"), self.selector, self.status, None))
        self.layout_.addWidget(self.identity)
        if getattr(backend, "managed", False) and kind in ("arm", "tool", "camera"):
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
        self.identity.setText(f"{d.vendor}  /  {model_label(d)}  /  Driver: {d.driver}" if d else "No device of this type is configured.")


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
        current = STEPS[b.step] if 0 <= b.step < len(STEPS) else "Cycle complete" if b.step == len(STEPS) else "Awaiting start"
        self.summary.setText(f"{current}  ·  {b.state}  ·  {b.elapsed:.1f} s" if b.interactive else "Task state unavailable from ROS inventory")
        self.progress.setValue(min(1100, int(b.elapsed / b.step_duration * 100)) if b.interactive else 0)
        if not self.compact and self.isVisible():
            fill_table(self.flow, [(f"{i+1:02d}   {step}",
                                    "Done" if b.step > i else b.state if b.step == i else "Pending")
                                   for i, step in enumerate(STEPS)])


class Overview(Page):
    def __init__(self, backend, models, navigate, expand):
        super().__init__(backend, "System overview", "Workcell visualization, device health and cycle execution")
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
            self.cards.addWidget(label("Waiting for the backend inventory", "muted", wrap=True))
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
                preview.present(camera, "RGB", b.scene_time, b.interactive and b.available(role))
        source = next((h for h in b.force_history.values() if h), ())
        self.wrench.set_samples(source)
        self.metrics[0].setText(f"{b.elapsed:.2f} s" if b.interactive and b.elapsed else "N/A")
        self.metrics[1].setText(str(b.cycles) if b.interactive else "N/A")
        self.metrics[2].setText(f"{max(abs(x[1][2]) for x in source):.2f} N" if source else "N/A")


class LegacyArmPanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.mode = QComboBox()
        for title, name in (("Cartesian tracking", "pose"), ("Cartesian high speed", "pose_max"),
                            ("Joint tracking", "joint"), ("Free drive", "free")):
            self.mode.addItem(title, name)
        self.buttons = {}
        def control(key, title, payload=None):
            button = action(title, lambda: backend.execute(key, payload() if payload else None))
            self.buttons[key] = button
            return button
        flexiv = column(
            label("Controller mode", "caption"),
            row(self.mode, control("mode", "Apply", self.mode.currentData)),
            spacing=4,
        )
        for key, title, hint in (
            ("joint", "Joint target · rad", "j1,j2,j3,j4,j5,j6,j7"),
            ("pose", "TCP pose · m, XYZW", "x,y,z,qx,qy,qz,qw"),
            ("delta", "Base relative MoveL · m, rad", "dx,dy,dz,drx,dry,drz"),
            ("tool_delta", "Tool relative MoveL · m, rad", "dx,dy,dz,drx,dry,drz"),
        ):
            edit = QLineEdit(placeholderText=hint)
            flexiv.addWidget(label(title, "caption"))
            flexiv.addLayout(row(edit, control(key, "Send", edit.text)))
        flexiv.addLayout(row(control("reset", "Reset pose"), control("zero", "Zero F/T")))
        self.flexiv_box = wrap(flexiv)
        layout = column()
        self.maintenance_reply = label("", "muted", wrap=True)
        self.pulsa_maintenance = wrap(column(
            row(control("pulsa_enable", "Enable robot"), control("pulsa_clear", "Clear alarm")),
            self.maintenance_reply, spacing=4,
        ))
        self.pulsa_maintenance.hide()
        layout.addWidget(self.pulsa_maintenance)
        self.step = QSpinBox()
        self.step.setRange(1, 50)
        self.step.setValue(10)
        self.step.setSuffix(" mm")
        self.step.setToolTip("Distance of one base-frame MoveL")
        self.nudges = {}
        self.nudge_titles = {}

        def nudge(axis, sign):
            def send(*_args, axis=axis, sign=sign):
                backend.execute("delta", base_step(axis, sign, self.step.value()))
            return send

        for axis, sign, title in (
            ("x", 1, "Forward +X"), ("x", -1, "Back −X"),
            ("y", 1, "Left +Y"), ("y", -1, "Right −Y"),
            ("z", 1, "Up +Z"), ("z", -1, "Down −Z"),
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
        self.joint_note = ""
        self.joint_line = QLineEdit(placeholderText="J1, J2, J3, J4, J5, J6")
        self.joint_line.setToolTip("Six absolute joint angles in degrees, separated by commas or spaces.")
        self.joint_speed = QSpinBox()
        self.joint_speed.setRange(1, 100)
        self.joint_speed.setValue(20)
        self.joint_speed.setSuffix(" %")
        self.joint_speed.setToolTip("VelJ ratio sent before the joint move. Lower is slower.")
        joint_layout = column(label("Joint angles", "caption"), spacing=4)
        joint_layout.addWidget(label("One line of absolute degrees: J1, J2, J3, J4, J5, J6", "muted", wrap=True))
        joint_layout.addWidget(self.joint_line)
        joint_layout.addLayout(row(label("VelJ", "mono"), self.joint_speed))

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
        move = action("Move to angles", send_joints)
        move.setToolTip("Sends VelJ, then one relative joint move from the current angles to these targets.")
        self.buttons["pulsa_joints"] = move
        joint_layout.addLayout(row(current, move))
        self.joint_box = wrap(joint_layout)
        self.model_panels = {"flexiv_rizon4": self.flexiv_box, PULSA: self.joint_box}
        for panel in self.model_panels.values():
            panel.setVisible(False)
            layout.addWidget(panel)
        layout.addWidget(control("stop", "Robot stop"))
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
        if pulsa:
            self.maintenance_reply.setText(getattr(self.backend, "pulsa_maintenance_reply", ""))
        self.step_label.setText("Dobot base step · user=0" if pulsa else "Base step")
        for (axis, sign), button in self.nudges.items():
            button.setEnabled(step_ready)
            sign_label = "+" if sign > 0 else "−"
            title = f"{sign_label}{axis.upper()}" if pulsa else self.nudge_titles[axis, sign]
            if button.text() != title:
                button.setText(title)
        for name, panel in self.model_panels.items():
            panel.setVisible(name == model)
        if pulsa:
            mode = getattr(self.backend, "pulsa_mode", lambda: None)()
            status = f"Reported mode: {PULSA_MODES.get(mode, 'Unknown')} ({mode})\n" if mode is not None else ""
        else:
            mode = self.backend.readbacks.get("mode")
            status = f"Reported mode: {mode[1]}\n" if mode else ""
        note = f"{self.joint_note}\n" if self.joint_note else ""
        self.info.setText(note + status + self.backend.arm_control_reason())


class Robot(DevicePage):
    def __init__(self, backend, models):
        super().__init__(backend, "Robot", "Joint feedback, flange pose and manual control", "arm")
        self.scene = RobotScene(models)
        self.joints = table(("Joint", "rad", "deg", "rad/s", "N·m"))
        header = self.joints.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Fixed)
        header.setStretchLastSection(True)
        for index, width in enumerate((55, 66, 68, 61, 58)):
            self.joints.setColumnWidth(index, width)
        self.joints.setMinimumHeight(230)
        self.tcp = label("TCP XYZ  ·  N/A", "mono", wrap=True)
        self.flange_caption = label("Flange pose", "caption", wrap=True)
        self.readback_fields = {}
        self.copy_buttons = {}

        def copy_row(key, caption):
            field = QPlainTextEdit(readOnly=True, placeholderText="N/A")
            field.setFont(QFont("DejaVu Sans Mono"))
            field.setWordWrapMode(QTextOption.WrapAtWordBoundaryOrAnywhere)
            field.setFixedHeight(3 * field.fontMetrics().lineSpacing() + 8)
            copy = action("Copy", lambda: QApplication.clipboard().setText(field.toPlainText()))
            field.setAccessibleName(caption.text())
            copy.setAccessibleName(f"Copy {caption.text()}")
            self.readback_fields[key], self.copy_buttons[key] = field, copy
            return column(caption, row(field, copy), spacing=3)

        state = panel("Robot state", wrap(column(
            self.joints, copy_row("rad", label("Joint angles · rad", "caption")),
            copy_row("deg", label("Joint angles · deg", "caption")),
            copy_row("flange", self.flange_caption), self.tcp, None,
        )))
        self.mode = QComboBox()
        self.mode.addItems(["Joint", "Cartesian"])
        self.mode.currentTextChanged.connect(self.rebuild_jog)
        self.jog = QWidget()
        self.jog_layout = column(spacing=4)
        self.jog.setLayout(self.jog_layout)
        self.jog_buttons = []
        self.reason = label("", "muted", wrap=True)
        self.capabilities = label("", "muted", wrap=True)
        self.legacy_panel = LegacyArmPanel(backend) if getattr(backend, "legacy", False) else None
        control = panel("Motion control", self.legacy_panel or wrap(column(
            row(label("Jog space", "caption"), self.mode), self.jog, self.reason, self.capabilities, None)))
        def on_release():
            if backend.interactive:
                backend.end_jog()
                self.refresh()
        self.release_jog = on_release
        state_scroll = scroll(state)
        state_scroll.setMinimumWidth(345)
        self.put(split(Qt.Horizontal, state_scroll, panel("Robot model", self.scene, scene_tools(self.scene)),
                       scroll(control), sizes=[345, 470, 265]))
        self.wire()

    def showEvent(self, event):
        super().showEvent(event)
        if self.legacy_panel:
            self.backend.robot_state_visible = True

    def hideEvent(self, event):
        super().hideEvent(event)
        if self.legacy_panel:
            self.backend.robot_state_visible = False

    def device_changed(self, *_):
        if self.backend.interactive:
            self.backend.end_jog()
        self.rebuild_jog()

    def rebuild_jog(self, *_):
        if self.backend.interactive:
            self.backend.end_jog()
        while self.jog_layout.count():
            item = self.jog_layout.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.jog_buttons = []
        d = self.device()
        if d:
            cartesian = self.mode.currentText() == "Cartesian"
            names = ("X", "Y", "Z") if cartesian else d.joint_names
            for index, name in enumerate(names):
                widgets = []
                for direction, text in ((-1, "−"), (1, "+")):
                    button = QPushButton(text)
                    button.setToolTip(f"Hold to jog {name} {text} in Mock")
                    if self.backend.interactive:
                        button.pressed.connect(lambda axis=index, sign=direction:
                                               self.backend.begin_jog(d.role, axis, sign, cartesian))
                        button.released.connect(self.release_jog)
                    self.jog_buttons.append(button)
                    widgets.append(button)
                self.jog_layout.addWidget(wrap(row(label(name, "mono"), None, *widgets)))
        self.refresh()

    def refresh(self):
        super().refresh()
        if not self.isVisible():
            return
        b, d = self.backend, self.device()
        positions = b.joints.get(d.role, ()) if d and b.available(d.role) else ()
        valid = d and len(positions) == len(d.joint_names) and bool(positions) and all(map(isfinite, positions))
        rad = tuple(f"{value:.6f}" for value in positions) if valid else ()
        deg = tuple(f"{degrees(value):.4f}" for value in positions) if valid else ()
        if d:
            velocities, efforts = b.joint_rates.get(d.role, ((), ())) if valid else ((), ())
            fill_table(self.joints, [
                (name, f"{positions[i]:.4f}" if valid else "N/A",
                 f"{degrees(positions[i]):.3f}" if valid else "N/A",
                 f"{velocities[i]:.3f}" if i < len(velocities) else "N/A",
                 f"{efforts[i]:.2f}" if i < len(efforts) else "N/A")
                for i, name in enumerate(d.joint_names)])

        else:
            fill_table(self.joints, [])
        tcp = b.tcp.get(d.role) if valid else None
        flange = b.flange.get(d.role) if valid else None
        if b.interactive and tcp:
            flange = ("Mock", "", tcp)
        caption, pose = "Flange pose", ()
        if flange and all(map(isfinite, flange[2])):
            frame, rotation, values = flange
            units = f"X,Y,Z m · {rotation}" if rotation else "X,Y,Z m"
            caption = f"Flange pose · {frame} · {units}"
            pose = tuple(f"{value:.6f}" for value in values)
        self.flange_caption.setText(caption)
        for key, values in (("rad", rad), ("deg", deg), ("flange", pose)):
            field = self.readback_fields[key]
            value = ", ".join(values)
            if field.toPlainText() != value:
                field.setPlainText(value)
            self.copy_buttons[key].setEnabled(bool(value))
        self.tcp.setText("TCP XYZ  " + ("  ".join(f"{n*1000:.1f}" for n in tcp) + " mm" if tcp else "N/A"))
        self.scene.set_state(d, positions if valid else None, b.mode)
        if self.legacy_panel:
            self.legacy_panel.refresh()
            return
        feature = "cartesian_jog" if self.mode.currentText() == "Cartesian" else "joint_jog"
        ready = bool(b.interactive and d and b.available(d.role) and b.supports(d.role, feature)
                     and b.state == "Ready" and b.owner in ("Free", "Manual"))
        for button in self.jog_buttons:
            button.setEnabled(ready)
        self.reason.setText("Hold to jog · 3 s timeout per press" if ready else "Jog unavailable for this mode, state or capability")
        self.capabilities.setText("\n".join(f"{CAPTIONS[f]}: {d.capability(f)}" for f in ("joint_jog", "cartesian_jog"))
                                  if d else "Capabilities unavailable")


class Tool(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "End effector", "Tool capabilities, command feedback and TCP availability", "tool")
        self.info = label("", wrap=True)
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
        readback = column(self.value, self.axes)
        readback.addWidget(self.preview, 1)
        readback.addWidget(self.motion)
        readback.addWidget(label("TCP / payload: N/A", "muted"))
        self.put(split(Qt.Horizontal,
                       panel("Tool information", wrap(column(self.info, None))),
                       panel("Tool state", wrap(readback)),
                       scroll(panel("Tool control", wrap(column(row(self.open, self.close_), self.target, self.apply_,
                                                                    self.axis_controls, self.maintenance,
                                                                    self.reason, None)))),
                       sizes=[300, 410, 285]))
        self.wire()

    def axis(self, axis, value):
        d, b = self.device(), self.backend
        if d is None:
            return
        if getattr(b, "legacy", False):
            b.execute("rgi_stop" if axis == "stop_rotation" else "rgi", (axis, value))
        elif b.interactive:
            b.command_axis(d.role, axis, value)

    def command(self, value):
        d = self.device()
        if d and self.backend.interactive:
            self.backend.command_tool(d.role, value)

    def refresh(self):
        super().refresh()
        b, d = self.backend, self.device()
        features = ("electric", "pneumatic", "vacuum", "linear_axis", "rotation_axis")
        value = b.tool_position.get(d.role) if d else None
        active = bool(d and b.interactive and b.available(d.role) and b.owner == "Free" and b.state == "Ready"
                      and any(b.supports(d.role, feature) for feature in features))
        self.info.setText("\n\n".join(f"{CAPTIONS[name]}  ·  {d.capability(name)}" for name in features) if d else "No tool profile")
        if value is None or not b.available(d.role):
            self.value.setText("Readback unavailable")
            self.motion.setValue(0)
        else:
            self.value.setText(f"{value:.0%}  ·  Mock command state")
            self.motion.setValue(round(value*100))
        axes = b.tool_axes.get(d.role) if d else None
        dual = bool(d and b.supports(d.role, "linear_axis") and b.supports(d.role, "rotation_axis"))
        self.axis_controls.setVisible(dual)
        self.axes.setVisible(dual)
        if dual:
            self.axes.setText(f"Linear: {axes[0]:.0f} raw    Rotary: {axes[1]:.1f}°" if axes else "Axis feedback unavailable")
        legacy = getattr(b, "legacy", False)
        axis_ready = b.ready("rgi") if legacy else active
        for button in (self.move_line, self.move_rotation, *self.linear_presets, *self.rot_presets):
            button.setEnabled(axis_ready)
        self.stop_rotation.setEnabled(b.ready("rgi_stop") if legacy else dual and b.available(d.role))
        if legacy:
            for button, key in zip(self.maintenance.findChildren(QPushButton), ("tool_init", "tool_clear")):
                button.setEnabled(b.ready(key))
        kind = next((name for name in features[:3] if d and b.supports(d.role, name)), "electric" if dual else "")
        diagram = (1 - axes[0]/1000.) if axes else value
        self.preview.update_tool(kind, diagram if d and b.available(d.role) else None)
        vacuum = kind == "vacuum"
        self.open.setText("Vacuum off" if vacuum else "Open")
        self.close_.setText("Vacuum on" if vacuum else "Close")
        for button in (self.open, self.close_):
            button.setVisible(not dual)
            button.setEnabled(active)
        for widget in (self.target, self.apply_):
            widget.setVisible(bool(d and not dual and b.supports(d.role, "electric")))
            widget.setEnabled(active)
        self.reason.setText("Legacy control requires manual ownership and ready feedback" if legacy and not axis_ready
                            else "Legacy service feedback appears in the event log" if legacy
                            else "Mock tool commands" if active else "Control unavailable")


class Cameras(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "Cameras", "Select an image stream and inspect camera capabilities", "camera")
        self.preview = CameraPreview()
        self.tabs = QTabWidget()
        self.streams = ("RGB", "Depth", "Point cloud")
        for name in self.streams:
            self.tabs.addTab(QWidget(), name)
        self.tabs.setMaximumHeight(39)
        self.tabs.currentChanged.connect(self.refresh)
        self.overlay = QCheckBox("Detection overlay", checked=True)
        self.overlay.setVisible(not getattr(backend, "legacy", False))
        self.overlay.toggled.connect(self.overlay_changed)
        self.detail = label("", "muted", wrap=True)
        self.put(split(Qt.Horizontal, panel("Camera view", wrap(column(self.tabs, self.preview)), self.overlay),
                       panel("Stream properties", wrap(column(self.detail, None))), sizes=[740, 300]))
        self.wire()

    def overlay_changed(self, enabled):
        self.preview.overlay = enabled
        self.preview.update()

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
        source = b.camera_sources.get(d.role, {}).get(stream) if d and live else None
        description = (f"\n\nROS topic: {source[0]}" if source else "\n\nWaiting for camera driver") if live else (
            "\n\nSource: synthetic Mock frame" if b.interactive else "\n\nFrame stream unavailable from ROS inventory"
        )
        self.detail.setText("\n\n".join(f"{CAPTIONS[c]}  ·  {d.capability(c)}" for c in features) + description
                            if d else "No configured camera")
        if self.isVisible():
            if live:
                self.preview.present_live(d, stream, b.camera(d.role if d else None, stream))
            else:
                self.preview.present(d, stream, b.scene_time, bool(d and b.interactive and b.available(d.role)
                                                                   and self.tabs.isTabEnabled(max(0, index))))


class Force(DevicePage):
    def __init__(self, backend):
        super().__init__(backend, "Force / Torque", "Monitor six-axis data by source and reference frame", "force")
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
        self.source.setText(f"{d.source or 'Unknown source'}\nFrame: mock_tcp\nRaw synthetic values" if d and b.interactive
                            else "Source and frame unavailable")
        history = b.force_history.get(d.role, ()) if d and b.available(d.role) else ()
        if self.isVisible():
            for plot in self.fields:
                plot.set_samples(history)
            fill_table(self.values, [(axis, f"{history[-1][1][i]:.3f}" if history else "N/A", "N" if i < 3 else "N·m")
                                     for i, axis in enumerate(AXES)])


class Conveyor(DevicePage):
    def __init__(self, backend, models):
        super().__init__(backend, "Conveyor", "Upper and lower line motion and encoder readback", "conveyor")
        self.scene = RobotScene(models, station=True)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0., .5)
        self.speed.setSingleStep(.05)
        self.speed.setDecimals(2)
        self.speed.setSuffix(" m/s")
        self.speed.setValue(.25)
        self.run = action("Run Mock line", lambda: self.command(True), "primary")
        self.stop = action("Stop line", lambda: self.command(False))
        self.readback = table(("Signal", "Value"))
        self.put(split(Qt.Horizontal, panel("Synchronized workcell", self.scene, scene_tools(self.scene)),
                       panel("Line controls", wrap(column(label("Speed target", "caption"), self.speed,
                                                        row(self.run, self.stop), self.readback))),
                       sizes=[700, 330]))
        self.wire()

    def command(self, enabled):
        if self.backend.interactive:
            self.backend.command_line(enabled, self.speed.value())

    def refresh(self):
        super().refresh()
        if not self.isVisible():
            return
        b, d = self.backend, self.device()
        arm = next((part for part in b.profile.devices if part.kind == "arm"), None)
        self.scene.set_state(arm, b.joints.get(arm.role) if arm else None, b.mode, b.line_pos)
        enabled = bool(d and b.interactive and b.state == "Ready" and b.owner == "Free" and b.available(d.role))
        self.run.setEnabled(enabled)
        self.stop.setEnabled(enabled and b.line_running)
        self.speed.setEnabled(enabled)
        current_speed = b.line_speed if b.line_running else 0
        fill_table(self.readback, [
            ("Line state", ("Running" if b.line_running else "Stopped") if b.interactive else "N/A"),
            ("Encoder position", f"{b.line_pos*1000:.1f} mm" if b.interactive else "N/A"),
            ("Line speed", f"{current_speed:.2f} m/s" if b.interactive else "N/A"),
            ("Synchronization error", "N/A"),
            ("PLC interlock", "Mock" if b.interactive else "N/A"),
        ])


class WaypointPanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.catalog = ()
        self.display_key = None
        self.details_task = None
        self.selector = QComboBox()
        self.target = QComboBox()
        self.description = label("", "muted", wrap=True)
        self.speed = QSpinBox()
        self.speed.setRange(1, 100)
        self.speed.setValue(50)
        self.speed.setSuffix(" %")
        self.preview = table(("Step", "Configured v", "Command v", "State"))
        self.info = label("", "muted", wrap=True)
        self.run = action("Start task", lambda: self.start(0), "primary")
        self.step = action("Run one point", lambda: self.start(self.target.currentData()))
        self.cancel = action("Cancel task", backend.stop_waypoints, "stop")
        controls = wrap(column(
            label("Behavior tree", "caption"), self.selector, self.description,
            wrap(row(label("Run speed multiplier", "caption"), self.speed, None)),
            wrap(row(self.run, self.cancel, None)),
            label("Single waypoint", "caption"), self.target, self.step, None,
        ))
        status = wrap(column(self.preview, self.info))
        self.setLayout(column(split(Qt.Horizontal, panel("Task selection", controls),
                                    panel("Execution", status), sizes=[320, 620])))
        self.selector.currentIndexChanged.connect(self.refresh)
        self.speed.valueChanged.connect(self.refresh)
        backend.changed.connect(self.refresh)
        self.refresh()

    def selected(self):
        selected_id = self.selector.currentData()
        return next((task for task in self.catalog if task.id == selected_id), None)

    def start(self, waypoint):
        task = self.selected()
        if task is None or waypoint is None:
            return
        destination = task.steps[waypoint - 1] if waypoint else task.title
        if QMessageBox.question(
            self, "Confirm PULSA 7 motion",
            f"Run {destination}? Confirm the selected route from the current arm position is clear "
            "and site personnel have authorized this motion.",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        ) == QMessageBox.Yes:
            self.backend.start_waypoints(task.id, self.speed.value(), waypoint)

    def refresh(self):
        catalog = self.backend.waypoint_catalog()
        if catalog != self.catalog:
            previous = self.selector.currentData()
            self.catalog = catalog
            self.selector.blockSignals(True)
            self.selector.clear()
            for task in catalog:
                self.selector.addItem(task.title, task.id)
            index = self.selector.findData(previous)
            if index >= 0:
                self.selector.setCurrentIndex(index)
            self.selector.blockSignals(False)
        task = self.selected()
        if task != self.details_task:
            self.details_task = task
            self.target.clear()
            if task:
                for index, name in enumerate(task.steps, 1):
                    self.target.addItem(name, index)
            self.description.setText(task.description if task else "Waiting for the task catalog")
        busy = self.backend.waypoint_busy()
        self.selector.setEnabled(not busy)
        self.speed.setEnabled(not busy)
        self.target.setEnabled(not busy)
        ready = task is not None and self.backend.waypoint_ready()
        self.run.setEnabled(ready)
        self.step.setEnabled(ready)
        self.cancel.setEnabled(self.backend.controls and busy)
        multiplier = self.speed.value()
        running_here = task is not None and task.id == self.backend.waypoint_task_id and busy
        active_step = self.backend.waypoint_step if running_here else 0
        key = (task, multiplier, active_step)
        if key != self.display_key:
            self.display_key = key
            rows = [
                (name, f"{base}%", f"{max(1, (base * multiplier + 50) // 100)}%",
                 "Current" if index == active_step else "")
                for index, (name, base) in enumerate(zip(task.steps, task.base_speeds), 1)
            ] if task else []
            fill_table(self.preview, rows)
        detail = self.backend.waypoint_message if busy or self.backend.waypoint_task_id else ""
        if ready and not detail:
            detail = "Ready"
        elif not busy and not ready and task:
            detail += "\nSelect PULSA 7, confirm idle feedback and turn off Manual control."
        self.info.setText(detail.strip())


class Tasks(Page):
    def __init__(self, backend):
        super().__init__(backend, "Tasks", "Dynamic insertion workflow")
        self.waypoints = WaypointPanel(backend) if getattr(backend, "managed", False) and hasattr(backend, "waypoint_ready") else None
        if self.waypoints is not None:
            self.put(self.waypoints)
            return
        self.workflow = Workflow(backend)
        self.mode = label(backend.mode, "chip")
        self.status = label("Pending", "metric")
        self.run = action("Start / resume", lambda: backend.start() if backend.interactive else None, "primary")
        self.pause = action("Pause", lambda: backend.pause() if backend.interactive else None)
        self.stop = action("Software stop", lambda: backend.stop() if backend.interactive else None, "stop")
        self.metrics = table(("Metric", "Value"))
        self.put(split(Qt.Horizontal, panel("Dynamic insertion", self.workflow, self.mode),
                       panel("Cycle control", wrap(column(self.status, row(self.run, self.pause), self.stop, self.metrics))),
                       sizes=[650, 400]))
        backend.changed.connect(self.refresh)
        self.refresh()

    def refresh(self):
        b = self.backend
        self.mode.setText(b.mode)
        self.status.setText(b.state)
        self.run.setEnabled(b.interactive and b.owner in ("Free", "Task") and b.state in ("Ready", "Paused"))
        self.pause.setEnabled(b.interactive and b.state == "Running")
        self.stop.setEnabled(b.interactive)
        if self.isVisible():
            fill_table(self.metrics, [
                ("Control owner", b.owner),
                ("Backend", "Mock task runner" if b.interactive else "Unavailable"),
                ("Elapsed", f"{b.elapsed:.2f} s" if b.interactive else "N/A"),
                ("Completed cycles", b.cycles if b.interactive else "N/A"),
                ("Tracking error", "N/A"), ("Retry count", "N/A"),
            ])


class Calibration(Page):
    def __init__(self, backend):
        super().__init__(backend, "Calibration", "Mock collection workflow and calibration availability")
        self.samples = 0
        self.method = QComboBox()
        self.method.addItems(["Hand–eye", "TCP", "Camera intrinsics", "Force zero", "Conveyor frame"])
        self.method.currentIndexChanged.connect(self.reset)
        self.summary = label("", "metric")
        self.preview = CameraPreview()
        self.progress = QProgressBar()
        self.progress.setRange(0, 6)
        self.record = action("Capture Mock sample", self.capture, "primary")
        reset = action("Reset", self.reset)
        state = panel("Sample collection", wrap(column(row(label("Method", "caption"), self.method), self.summary,
                                                       self.progress, row(self.record, reset),
                                                       label("Calibration solver and result application unavailable.", "muted", wrap=True), None)))
        self.put(split(Qt.Horizontal, panel("Reference feed", self.preview), state, sizes=[690, 350]))
        backend.changed.connect(self.refresh)
        backend.inventory_changed.connect(self.reset)
        self.refresh()

    def capture(self):
        b = self.backend
        if not b.interactive or b.state != "Ready" or b.owner != "Free" or self.samples >= 6:
            return
        self.samples += 1
        b.log("INFO", "workcell", "Calibration", f"Mock sample {self.samples}/6 · {self.method.currentText()}")
        self.refresh()

    def reset(self, *_):
        self.samples = 0
        self.refresh()

    def refresh(self):
        b = self.backend
        self.record.setEnabled(b.interactive and self.samples < 6 and b.state == "Ready" and b.owner == "Free")
        self.progress.setValue(self.samples)
        self.summary.setText(f"{self.samples} / 6 samples" if b.interactive else "Collection unavailable")
        if self.isVisible():
            camera = next((d for d in b.profile.devices if d.kind == "camera"), None)
            self.preview.present(camera, "RGB", b.scene_time,
                                 bool(camera and b.interactive and b.available(camera.role)))


class Diagnostics(Page):
    def __init__(self, backend):
        super().__init__(backend, "Diagnostics", "Device health, status freshness and event trace")
        self.devices = table(("Device", "Driver", "Health"))
        self.metrics = table(("Signal", "Value"))
        self.target = QComboBox()
        self.trigger_fault = action("Fault", lambda: self.inject("Fault"))
        self.trigger_offline = action("Disconnect", lambda: self.inject("Offline"))
        self.trigger_stale = action("Timeout", lambda: self.inject("Stale"))
        self.restore = action("Restore", lambda: self.inject("Online"))
        self.conflict = QCheckBox("Simulate control conflict")
        self.conflict.toggled.connect(self.toggle_conflict)
        scenarios = panel("Mock fault scenarios", wrap(column(
            self.target, row(self.trigger_fault, self.trigger_offline, self.trigger_stale, self.restore), self.conflict)))
        health = split(Qt.Horizontal, panel("Device health", self.devices), panel("Backend telemetry", self.metrics),
                       scenarios, sizes=[360, 310, 380])
        self.events = Events(backend)
        self.put(split(Qt.Vertical, health, panel("Events", self.events), sizes=[285, 340]))
        backend.changed.connect(self.refresh)
        backend.inventory_changed.connect(self.inventory)
        self.inventory()

    def inventory(self):
        old = self.target.currentText()
        self.target.clear()
        self.target.addItems([d.role for d in self.backend.profile.devices])
        self.target.setCurrentText(old)
        self.refresh()

    def inject(self, status):
        if self.backend.interactive:
            self.backend.inject(self.target.currentText(), status)

    def toggle_conflict(self, enabled):
        if self.backend.interactive:
            self.backend.conflict(enabled)
            self.refresh()

    def refresh(self):
        if not self.isVisible():
            return
        b = self.backend
        fill_table(self.devices, [(d.role, d.driver, b.health.get(d.role, "Unknown")) for d in b.profile.devices])
        age = b.age()
        faults = sum(status in ("Offline", "Fault", "Stale") for status in b.health.values())
        fill_table(self.metrics, [
            ("Mode", b.mode), ("Local receipt age", f"{age*1000:.0f} ms" if age is not None else "N/A"),
            ("Active device issues", faults), ("Control loop", "N/A"), ("Network latency", "N/A"),
        ])
        for button in (self.trigger_fault, self.trigger_offline, self.trigger_stale, self.restore):
            button.setEnabled(b.interactive and bool(self.target.currentText()))
        self.conflict.setEnabled(b.interactive and b.state not in ("Running", "Paused"))
        self.conflict.blockSignals(True)
        self.conflict.setChecked(b.owner == "External")
        self.conflict.blockSignals(False)


class Settings(Page):
    def __init__(self, backend):
        super().__init__(backend, "Settings", "Inspect workcell bindings and manage device profiles")
        self.workcell = label("Waiting for workcell", "metric")
        self.devices = table(("Role", "Type", "Vendor", "Model", "Driver", "Capabilities"))
        self.managed = getattr(backend, "managed", False)
        self.open = action("Import machine YAML" if self.managed else "Import Mock YAML", self.open_profile)
        self.save = action("Export current YAML", self.save_profile)
        if self.managed:
            self.save.hide()
            self.machine_path = QLineEdit(str(Path.home() / ".ros/plugconfig/anyplug.machine.yaml"))
            self.machine_path.setPlaceholderText("Path to machine YAML")
            self.machine_path.returnPressed.connect(self.open_profile)
            self.browse = action("Browse…", self.browse_machine_file)
            self.import_notice = label("Import saves the configuration without starting drivers.", "muted", wrap=True)
            self.manager_notice = label("", "muted", wrap=True)
            backend.manager_reply.connect(self.machine_import_reply)
        self.selection = QComboBox()
        self.apply_ = action("Apply Mock profile", self.apply_profile, "primary")
        if self.managed:
            path_row = row(self.machine_path, self.browse, self.open)
            path_row.setStretch(0, 1)
            profile_controls = column(self.workcell, path_row, self.manager_notice, self.import_notice)
        else:
            profile_controls = column(self.workcell, row(self.selection, self.apply_, None, self.open, self.save))
        top = panel("Workcell profile", wrap(profile_controls))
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
        self.selection.clear()
        if b.interactive:
            self.selection.addItems(list(b.profiles))
            self.selection.setCurrentText(b.profile.id)
        fill_table(self.devices, [
            (d.role, KINDS.get(d.kind, d.kind), d.vendor, model_label(d), d.driver,
             ", ".join(CAPTIONS.get(name, name) for name, state in d.capabilities if state == "Supported") or "Unknown")
            for d in b.profile.devices
        ])
        fill_table(self.map, [(d.role, "N/A", model_label(d)) for d in b.profile.devices])
        self.refresh()

    def refresh(self):
        b = self.backend
        editable = b.interactive and b.state not in ("Running", "Paused") and b.owner in ("Free", "—")
        for widget in (self.selection, self.open, self.apply_):
            widget.setEnabled(editable)
        if self.managed:
            connected = b.manager_connected()
            self.open.setEnabled(connected and not b.manager_busy)
            self.manager_notice.setText("Waiting for Device Manager status or service. Check the managed launcher and ROS domain."
                                        if not connected else "Device Manager connected · request in progress"
                                        if b.manager_busy else "Device Manager connected")
        self.save.setEnabled(b.interactive)
        self.mode.setText(f"{b.mode}\n\n"
                          + ("Synthetic fixtures run locally and expose no hardware transport." if b.interactive
                             else "Driver lifecycle is handled by the background Device Manager." if self.managed
                             else "ROS WorkcellStatus subscription. Device lifecycle and command services are unavailable."))

    def apply_profile(self):
        if self.backend.interactive and self.selection.currentText():
            self.backend.apply(self.selection.currentText())

    def machine_import_reply(self, role, operation, accepted, message):
        if operation != "import":
            return
        self.import_notice.setText(("Import complete · " if accepted else "Import failed · ") + message)

    def browse_machine_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load machine YAML", self.machine_path.text(), "YAML (*.yaml *.yml)",
            options=QFileDialog.DontUseNativeDialog,
        )
        if path:
            self.machine_path.setText(path)
            self.import_notice.setText("File selected. Click Import machine YAML to save its device settings.")

    def open_profile(self):
        if self.managed:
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
            return
        if not self.backend.interactive:
            return
        path, _ = QFileDialog.getOpenFileName(
            self, "Load workcell YAML", filter="YAML (*.yaml *.yml)", options=QFileDialog.DontUseNativeDialog)
        if path:
            try:
                if not self.backend.import_profile(path):
                    QMessageBox.warning(self, "Profile not applied", "Release workcell control before importing.")
            except (OSError, ValueError, TypeError) as error:
                QMessageBox.warning(self, "Invalid profile", str(error))
            except Exception as error:
                QMessageBox.warning(self, "Cannot read YAML", str(error))

    def save_profile(self):
        if not self.backend.interactive:
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "Export workcell YAML", f"{self.backend.profile.id}.yaml", "YAML (*.yaml)",
            options=QFileDialog.DontUseNativeDialog)
        if path:
            try:
                save_profile(Path(path), self.backend.profile)
            except OSError as error:
                QMessageBox.warning(self, "Export failed", str(error))
