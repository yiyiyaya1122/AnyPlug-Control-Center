"""Small configuration UI shared by the Robot, Tool and Camera pages."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QFormLayout, QLineEdit,
    QPushButton, QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

from .widgets import CardDialog, alert, confirm, label, row, set_chip, show_detail


TONES = {
    "Ready": "good", "Starting": "warn", "Stopping": "warn", "Restarting": "warn",
    "Failed": "bad", "Fault": "warn", "External": "cyan",
}


def model_catalog(snapshot):
    """Use the installed model list. A manager started earlier still publishes the old list."""
    published = (snapshot or {}).get("models") or {}
    try:
        from anyplug_device_manager.registry import MODELS
    except ImportError:
        return published, ""
    notice = ""
    if "dobot_pulsa7" in MODELS and "dobot_pulsa7" not in published:
        notice = ("Device Manager is still running the previous build. "
                  "Quit Control Center and start it again before saving PULSA 7.")
    return MODELS, notice


class ConfigurationDialog(CardDialog):
    def __init__(self, models, device, parent=None, notice=""):
        super().__init__(parent, f"Configure {device['label']}", width=460)
        self.models = models
        self.saved = device.get("saved") or {}
        self.model = QComboBox()
        self.model.setMinimumWidth(240)
        self.model.setMinimumHeight(32)
        for key, schema in models.items():
            if schema.get("kind") == device["kind"]:
                self.model.addItem(schema["label"], key)
        popup = self.model.view()
        popup.setStyleSheet("background: #121a22; color: #f4f8fb; selection-background-color: #1d6f84; selection-color: #ffffff;")
        if notice:
            self.add_widget(label(notice, "muted", wrap=True))
        self.add_layout(row(label("Manufacturer / Model"), self.model))
        self.form = QFormLayout()
        self.form.setContentsMargins(0, 0, 0, 0)
        self.form.setSpacing(8)
        self.form.setHorizontalSpacing(12)
        self.add_layout(self.form)
        self.set_buttons(("Save", self.accept), ("Cancel", self.reject), False)
        self.fields = {}
        index = self.model.findData(self.saved.get("model"))
        if index >= 0:
            self.model.setCurrentIndex(index)
        self.model.currentIndexChanged.connect(self.rebuild)
        self.rebuild()

    def rebuild(self):
        while self.form.rowCount():
            self.form.removeRow(0)
        self.fields.clear()
        key = self.model.currentData()
        if key is None:
            return
        saved = self.saved.get("configuration", {}) if key == self.saved.get("model") else {}
        for name, spec in self.models[key]["fields"].items():
            value = saved.get(name, spec["default"])
            if spec["type"] == "bool":
                widget = QCheckBox()
                widget.setChecked(value)
                read = widget.isChecked
            elif spec["type"] == "integer":
                widget = QSpinBox()
                widget.setRange(spec["minimum"], spec["maximum"])
                widget.setValue(value)
                read = widget.value
            else:
                widget = QLineEdit(value)
                widget.setMaxLength(160)
                read = widget.text
            self.fields[name] = read
            self.form.addRow(spec["label"], widget)

    def configuration(self):
        saved = self.saved.get("configuration", {}) if self.saved.get("model") == self.model.currentData() else {}
        return {**saved, **{key: read() for key, read in self.fields.items()}}


class ManagedDevicePanel(QWidget):
    def __init__(self, backend, selector):
        super().__init__()
        self.backend, self.selected = backend, selector.currentData
        self.state = label("Manager unavailable", "chip")
        self.detail = label("", "muted", wrap=True)
        self.buttons = {name: QPushButton(text) for name, text in (
            ("save", "Configure"), ("start", "Start driver"), ("stop", "Stop driver"),
            ("restart", "Restart"), ("log", "Driver log"))}
        for name, button in self.buttons.items():
            button.setCursor(Qt.PointingHandCursor)
            button.clicked.connect(lambda _, operation=name: self.invoke(operation))
        self.buttons["start"].setObjectName("primary")
        self.buttons["stop"].setObjectName("stop")
        self.buttons["save"].setToolTip("Choose and save the model and driver settings for this device.")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        self.detail.setWordWrap(True)
        self.detail.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        layout.addLayout(row(self.state, self.detail, None, *self.buttons.values()))
        selector.currentIndexChanged.connect(self.refresh)
        backend.changed.connect(self.refresh)
        backend.manager_reply.connect(self.reply)
        self.refresh()

    def device(self):
        return self.backend.managed_device(self.selected())

    def refresh(self):
        if not self.isVisible():
            return
        backend, device = self.backend, self.device()
        found = bool(device and backend.manager_connected())
        state = device["state"] if found else "Manager unavailable"
        if found and state == "Ready" and (device.get("active") or {}).get("model") == "aubo_is7":
            set_chip(self.state, "Connected · telemetry", "cyan")
        else:
            set_chip(self.state, state, TONES.get(state, ""))
        running = bool(found and device["managed"])
        disconnected = bool(found and device.get("stop_requires_confirmation"))
        transitional = state in ("Starting", "Stopping", "Restarting")
        for key, allowed in (
            ("save", found), ("start", found and not running and not transitional and state != "External"
             and bool(device["saved"])), ("stop", running and state != "Stopping"),
            ("restart", running and not transitional and not disconnected), ("log", found),
        ):
            self.buttons[key].setEnabled(allowed and not backend.manager_busy and
                not (getattr(backend, "aubo_command_active", False) and device and
                     device["id"] == "arm_main" and key != "log"))
        if found:
            detail = device["detail"] or ""
            if (device.get("active") or {}).get("model") == "aubo_is7":
                detail = detail.removeprefix("Read-only · ")
            if disconnected:
                detail += " · Stop driver requires on-site confirmation. Configure can save the model for the next start."
            elif running and state == "Fault" and device["kind"] == "arm" and "stop_requires_confirmation" not in device:
                detail += " · The running Device Manager does not support stopping a disconnected arm."
            saved = device["saved"]
            if device["active"] and saved and device["active"] != saved:
                models = backend.manager_snapshot.get("models", {})
                model = saved["model"]
                detail += f" · Next start: {models.get(model, {}).get('label', model)}."
            if device["age_ms"] is not None:
                detail += f" · Feedback age {device['age_ms']} ms"
            self.detail.setText(detail)
        else:
            self.detail.setText("Start the background Device Manager to configure drivers here.")

    def invoke(self, operation):
        device = self.device()
        if not device:
            return
        backend = self.backend
        if operation == "save":
            models, notice = model_catalog(backend.manager_snapshot)
            dialog = ConfigurationDialog(models, device, self, notice)
            if dialog.exec_() == QDialog.Accepted:
                backend.request_manager(device["id"], operation, dialog.model.currentData(), dialog.configuration())
        elif operation == "stop" and device.get("stop_requires_confirmation"):
            if confirm(
                self, "Stop disconnected robot driver",
                "Robot feedback is unavailable. Verify on site that the arm is stationary and the task is stopped. "
                "This closes the driver process. Use the physical stop controls if motion needs to be stopped.",
            ):
                backend.request_manager(device["id"], "stop_disconnected")
        elif operation in ("start", "restart") and device["kind"] in ("arm", "tool"):
            if confirm(
                self, "Start actuator driver",
                "The driver can initialize or enable the connected device. Confirm site authorization.",
            ):
                backend.request_manager(device["id"], operation)
        else:
            backend.request_manager(device["id"], operation)

    def reply(self, role, operation, accepted, message):
        if role != self.selected() or not self.isVisible():
            return
        if operation == "log":
            show_detail(self, "Driver log", "Recent driver output" if accepted else "Could not read log", message)
        elif not accepted:
            alert(self, "Device operation failed", message)
