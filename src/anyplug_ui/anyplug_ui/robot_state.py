"""Read-only robot telemetry panel shared by all robot models."""
from math import degrees, isfinite

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication, QFrame, QGridLayout, QLineEdit, QPushButton, QSizePolicy, QWidget

from .widgets import column, label, row, set_chip


MODE_DISPLAY = {
    "read_only": ("Telemetry", "cyan"),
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
    "brakes_closed": ("Powered · brakes on", "warn"),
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


def csv_numbers(values, places, *, trim=True):
    formatted = (f"{value:.{places}f}" for value in values)
    if trim:
        formatted = (text.rstrip("0").rstrip(".") for text in formatted)
    return ",".join(formatted)


def compact_chip(text, accessible):
    chip = label(text, "chip")
    chip.setAccessibleName(accessible)
    chip.setAlignment(Qt.AlignCenter)
    chip.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)
    chip.setMinimumHeight(24)
    return chip


class RobotStatePanel(QWidget):
    def __init__(self, backend):
        super().__init__()
        self.setObjectName("robotState")
        self.backend = backend
        self.mode = compact_chip("Unreported", "Controller mode")
        self.native_mode = label("", "robotNativeMode")
        self.native_mode.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.status = compact_chip("Unavailable", "Robot status")
        states = QGridLayout()
        states.setContentsMargins(0, 0, 0, 0)
        states.setHorizontalSpacing(12)
        states.setVerticalSpacing(4)
        states.addWidget(label("Controller mode", "caption"), 0, 0)
        states.addWidget(label("Robot status", "caption"), 0, 1)
        states.addWidget(self.mode, 1, 0, Qt.AlignLeft | Qt.AlignVCenter)
        states.addWidget(self.status, 1, 1, Qt.AlignLeft | Qt.AlignVCenter)
        states.addWidget(self.native_mode, 2, 0, 1, 2)
        states.setColumnStretch(0, 3)
        states.setColumnStretch(1, 2)

        self.readback_fields = {}
        self.copy_buttons = {}
        self.copy_tokens = {}
        speed = self.copy_field("speed", "global speed")
        speed_card = card(row(label("Global Speed", "section"), None, self.copy_buttons["speed"]),
                          label("Speed ratio", "caption"), speed)
        flange = self.copy_field("flange", "flange pose")
        self.flange_reference = label("Frame and coordinates unavailable", "caption", wrap=True)
        self.pose_title = label("Flange Pose", "section")
        flange_card = card(row(self.pose_title, None, self.copy_buttons["flange"]),
                           self.flange_reference, flange)

        wrench = self.copy_field("wrench", "TCP wrench")
        self.wrench_source = label("Force N · Torque N·m · Feedback unavailable", "caption", wrap=True)
        wrench_card = card(row(label("TCP Wrench", "section"), None, self.copy_buttons["wrench"]),
                           self.wrench_source, wrench)

        joints = column(label("Joint Angles", "section"), spacing=5)
        for unit in ("rad", "deg"):
            field = self.copy_field(unit, f"joint angles in {unit}")
            joints.addLayout(row(label(unit, "caption"), None, self.copy_buttons[unit]))
            joints.addWidget(field)
        self.speed_card = speed_card
        self.setLayout(column(card(states), speed_card, flange_card, wrench_card, card(joints), None))

    def copy_field(self, key, description):
        field = QLineEdit(readOnly=True, placeholderText="N/A", objectName="robotStateReadback")
        field.setAccessibleName(description)
        button = QPushButton("Copy", enabled=False, objectName="robotStateCopy")
        button.setCursor(Qt.PointingHandCursor)
        button.setAccessibleName(f"Copy {description}")
        button.setMinimumWidth(68)
        button.clicked.connect(lambda _checked=False, name=key: self.copy_readback(name))
        self.readback_fields[key] = field
        self.copy_buttons[key] = button
        return field

    def copy_readback(self, key):
        text = self.readback_fields[key].text()
        if not text:
            return
        clipboard = QApplication.clipboard()
        clipboard.setText(text)
        field = self.readback_fields[key]
        field.setFocus()
        field.selectAll()
        button = self.copy_buttons[key]
        button.setText("Copied")
        button.setProperty("copied", True)
        button.style().unpolish(button)
        button.style().polish(button)
        token = self.copy_tokens.get(key, 0) + 1
        self.copy_tokens[key] = token
        QTimer.singleShot(1200, lambda name=key, current=token: self.restore_copy(name, current))

    def restore_copy(self, key, token):
        if self.copy_tokens.get(key) != token:
            return
        button = self.copy_buttons[key]
        button.setText("Copy")
        button.setProperty("copied", False)
        button.style().unpolish(button)
        button.style().polish(button)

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
        button = self.copy_buttons[key]
        button.setEnabled(bool(text))
        if not text and button.text() != "Copy":
            self.copy_tokens[key] = self.copy_tokens.get(key, 0) + 1
            self.restore_copy(key, self.copy_tokens[key])

    def refresh(self, role, positions):
        readback = self.backend.arm_readback(role)
        set_chip(self.mode, *MODE_DISPLAY.get(readback.mode, ("Unreported", "")))
        set_chip(self.status, *STATUS_DISPLAY.get(readback.status, ("Unavailable", "")))
        self.native_mode.setVisible(bool(readback.native_mode))
        self.native_mode.setText(readback.native_mode)
        self.native_mode.setToolTip(readback.native_mode)

        flange = self.backend.flange.get(role) if positions else None
        reference, pose = "Frame and coordinates unavailable", ""
        if flange and flange[2] and all(map(isfinite, flange[2])):
            frame, rotation, values = flange
            xyz_unit = "mm" if rotation == "Rx,Ry,Rz °" else "m"
            reference = f"{frame or 'Frame unavailable'} · x,y,z ({xyz_unit})"
            if rotation:
                reference += f" · {rotation.lower()}"
            pose = csv_numbers(values, 4, trim=False)
        aubo = getattr(self.backend, "arm_model", lambda: "")() == "aubo_is7"
        self.pose_title.setText("TCP Pose" if aubo else "Flange Pose")
        if aubo:
            data = self.backend.manager_snapshot.get("aubo") if positions else None
            pose = ""
            reference = "Base · x,y,z (mm) · rx,ry,rz (rad)"
            if data:
                tcp = data["tcp"]
                pose = csv_numbers([v*1000 for v in tcp[:3]] + list(tcp[3:]), 4)
        self.flange_reference.setText(reference)
        self.set_readback("flange", pose)
        self.set_readback("rad", csv_numbers(positions or (), 4, trim=False))
        self.set_readback("deg", csv_numbers(map(degrees, positions or ()), 4, trim=False))

        source = readback.wrench_source if readback.wrench else "Feedback unavailable"
        self.wrench_source.setText(f"Force N · Torque N·m · {source}")
        wrench = ""
        if readback.wrench and all(map(isfinite, readback.wrench)):
            wrench = csv_numbers(readback.wrench, 3)
        self.set_readback("wrench", wrench)
        reader = getattr(self.backend, "pulsa_global_speed", None)
        pulsa = getattr(self.backend, "arm_model", lambda: "")() == "dobot_pulsa7"
        self.speed_card.setVisible(pulsa)
        speed = ""
        if pulsa and positions and callable(reader):
            current = reader()
            if current is not None:
                speed = f"{current} %"
        self.set_readback("speed", speed)
