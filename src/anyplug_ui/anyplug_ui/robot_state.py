"""Read-only robot telemetry panel shared by all robot models."""
from math import degrees, isfinite

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication, QFrame, QGridLayout, QLineEdit, QPushButton, QSizePolicy, QWidget

from .widgets import AXES, column, label, row, set_chip


MODE_DISPLAY = {
    "cartesian_tracking": ("Cartesian tracking", "cyan"),
    "joint_tracking": ("Joint tracking", "blue"),
    "free_drive": ("Free drive", "warn"),
    "plan_execution": ("Plan execution", "cyan"),
    "primitive_execution": ("Primitive execution", "cyan"),
    "force_control": ("Force control", "cyan"),
    "cartesian_jog": ("Cartesian jog", "cyan"),
    "joint_jog": ("Joint jog", "good"),
}
STATUS_DISPLAY = {
    "enabled": ("Enabled", "good"),
    "enabled_idle": ("Enabled · idle", "good"),
    "running": ("Running", "cyan"),
    "jogging": ("Jogging", "cyan"),
    "manual": ("Manual", "warn"),
    "initializing": ("Initializing", "warn"),
    "brakes_open": ("Brakes open", "warn"),
    "powered_off": ("Powered off", "warn"),
    "disabled": ("Disabled", "warn"),
    "paused": ("Paused", "warn"),
    "stopped": ("Stopped", "warn"),
    "disconnected": ("Disconnected", "warn"),
    "alarm": ("Alarm", "bad"),
    "estop": ("E-stop", "bad"),
    "collision": ("Collision", "bad"),
    "simulated": ("Simulated", "cyan"),
}


def card(*items):
    frame = QFrame(objectName="robotStateCard")
    layout = column(*items, spacing=5)
    layout.setContentsMargins(8, 7, 8, 8)
    frame.setLayout(layout)
    return frame


def csv_numbers(values, places):
    return ",".join(f"{value:.{places}f}".rstrip("0").rstrip(".") for value in values)


class RobotStatePanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.backend = backend
        self.mode = label("Unreported", "chip", wrap=True)
        self.mode.setAccessibleName("Controller mode")
        self.native_mode = label("", "robotNativeMode")
        self.native_mode.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.status = label("Unavailable", "chip", wrap=True)
        self.status.setAccessibleName("Robot status")
        states = QGridLayout()
        states.setContentsMargins(0, 0, 0, 0)
        states.setHorizontalSpacing(8)
        states.addLayout(column(label("Controller mode", "caption"), self.mode, self.native_mode, spacing=3), 0, 0)
        states.addLayout(column(label("Robot status", "caption"), self.status, None, spacing=3), 0, 1)
        states.setColumnStretch(0, 3)
        states.setColumnStretch(1, 2)

        self.readback_fields = {}
        self.copy_buttons = {}
        flange = self.copy_field("flange", "flange pose")
        self.flange_reference = label("Frame and coordinates unavailable", "caption", wrap=True)
        flange_card = card(row(label("Flange Pose", "section"), None, self.copy_buttons["flange"]),
                           self.flange_reference, flange)

        self.wrench_source = label("Force N · Torque N·m", "caption", wrap=True)
        wrench_axes = QGridLayout()
        wrench_axes.setContentsMargins(0, 0, 0, 0)
        wrench_axes.setHorizontalSpacing(2)
        wrench_axes.setVerticalSpacing(2)
        self.wrench_values = []
        for index, name in enumerate(AXES):
            title = label(name, "caption")
            value = label("—", "robotWrenchValue")
            value.setAccessibleName(name)
            wrench_axes.addWidget(title, 0, index, Qt.AlignCenter)
            wrench_axes.addWidget(value, 1, index, Qt.AlignCenter)
            wrench_axes.setColumnStretch(index, 1)
            self.wrench_values.append(value)
        wrench_card = card(label("TCP Wrench", "section"), self.wrench_source, wrench_axes)

        joints = column(label("Joint Angles", "section"), spacing=5)
        for unit in ("rad", "deg"):
            field = self.copy_field(unit, f"joint angles in {unit}")
            joints.addLayout(row(label(unit, "caption"), None, self.copy_buttons[unit]))
            joints.addWidget(field)
        self.setLayout(column(card(states), flange_card, wrench_card, card(joints), None))

    def copy_field(self, key, description):
        field = QLineEdit(readOnly=True, placeholderText="N/A", objectName="robotStateReadback")
        field.setAccessibleName(description)
        button = QPushButton("Copy", enabled=False, objectName="robotStateCopy")
        button.setAccessibleName(f"Copy {description}")
        button.clicked.connect(lambda: QApplication.clipboard().setText(field.text()))
        self.readback_fields[key] = field
        self.copy_buttons[key] = button
        return field

    def set_readback(self, key, text):
        field = self.readback_fields[key]
        previous = field.text()
        if text != previous:
            start = field.selectionStart()
            length = field.selectionLength()
            cursor = field.cursorPosition() if field.hasFocus() else 0
            field.setText(text)
            field.setToolTip(text)
            field.setCursorPosition(min(cursor, len(text)))
            if start == 0 and length == len(previous) and length:
                field.selectAll()
            elif 0 <= start < len(text) and length:
                field.setSelection(start, min(length, len(text) - start))
        self.copy_buttons[key].setEnabled(bool(text))

    def refresh(self, role, positions):
        readback = self.backend.arm_readback(role)
        set_chip(self.mode, *MODE_DISPLAY.get(readback.mode, ("Unreported", "")))
        set_chip(self.status, *STATUS_DISPLAY.get(readback.status, ("Unavailable", "")))
        self.native_mode.setVisible(bool(readback.native_mode))
        self.native_mode.setText(readback.native_mode)
        self.native_mode.setToolTip(readback.native_mode)

        flange = self.backend.flange.get(role) if positions else None
        if not flange and positions and self.backend.interactive and role in self.backend.tcp:
            flange = ("Mock", "", self.backend.tcp[role])
        reference, pose = "Frame and coordinates unavailable", ""
        if flange and flange[2] and all(map(isfinite, flange[2])):
            frame, rotation, values = flange
            reference = f"{frame or 'Frame unavailable'} · X,Y,Z (m)"
            if rotation:
                reference += f" · {rotation}"
            pose = csv_numbers(values, 6)
        self.flange_reference.setText(reference)
        self.set_readback("flange", pose)
        self.set_readback("rad", csv_numbers(positions or (), 6))
        self.set_readback("deg", csv_numbers(map(degrees, positions or ()), 4))

        source = readback.wrench_source if readback.wrench else "Feedback unavailable"
        self.wrench_source.setText(f"Force N · Torque N·m · {source}")
        values = readback.wrench or (None,) * len(self.wrench_values)
        for display, value in zip(self.wrench_values, values):
            if value is None:
                display.setText("—")
            else:
                display.setText(f"{value:.3f}" if abs(value) < 100 else f"{value:.4g}")
