import argparse
import os
from pathlib import Path
import signal
import sys
from time import strftime

from PyQt5.QtCore import QEvent, QSize, Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QFrame, QMainWindow, QMessageBox, QPushButton, QStackedWidget,
    QToolButton, QWidget,
)

from .backend import MockBackend, RosBackend
from .pages import Calibration, Cameras, Conveyor, Diagnostics, Force, Overview, Robot, Settings, Tasks, Tool
from .theme import QSS, icon
from .widgets import column, label, row, set_chip, status_tone

VERSION = "0.1.0"
PAGES = ("Overview", "Robot", "End effector", "Cameras", "Force / Torque", "Conveyor",
         "Tasks", "Calibration", "Diagnostics", "Settings")
SHOTS = ("01_overview", "02_robot", "03_end_effector", "04_cameras", "05_force_torque", "06_conveyor",
         "07_tasks", "08_calibration", "09_diagnostics", "10_settings")


class MainWindow(QMainWindow):
    def __init__(self, backend, models):
        super().__init__()
        self.backend = backend
        self.setWindowTitle("AnyPlug Control Center")
        self.setWindowIcon(icon("logo", "#55dcee", 48))
        self.setMinimumSize(1120, 695)
        self.resize(1540, 920)
        self.collapsed = False
        frame = QWidget(objectName="app")
        self.setCentralWidget(frame)
        self.stack = QStackedWidget()
        self.nav_buttons = {}
        self.pages = {
            "Overview": Overview(backend, models, self.navigate, self.toggle_fullscreen),
            "Robot": Robot(backend, models),
            "End effector": Tool(backend),
            "Cameras": Cameras(backend),
            "Force / Torque": Force(backend),
            "Conveyor": Conveyor(backend, models),
            "Tasks": Tasks(backend),
            "Calibration": Calibration(backend),
            "Diagnostics": Diagnostics(backend),
            "Settings": Settings(backend),
        }
        for page in self.pages.values():
            self.stack.addWidget(page)
        self.body = row(self.build_nav(), self.stack, spacing=0)
        self.body.setStretch(1, 1)
        self.root = column(self.build_top(), self.body, self.build_footer(), spacing=0)
        self.root.setStretch(1, 1)
        frame.setLayout(self.root)
        backend.inventory_changed.connect(self.update_profiles)
        backend.changed.connect(self.refresh)
        self.update_profiles()
        self.navigate("Overview")
        self.refresh()
        self.clock = QTimer(self, interval=1000)
        self.clock.timeout.connect(self.refresh)
        self.clock.start()

    def build_top(self):
        bar = QFrame(objectName="top")
        bar.setMinimumHeight(61)
        brand = label()
        brand.setPixmap(icon("logo", "#54deed", 30).pixmap(30, 30))
        title = label("AnyPlug", "brand")
        suffix = label("CONTROL CENTER", "caption")
        branding = row(brand, column(title, suffix, spacing=0), spacing=7)
        self.profile_box = QComboBox()
        self.profile_box.setMinimumWidth(146)
        self.profile_box.setMaximumWidth(195)
        self.profile_box.currentTextChanged.connect(self.switch_profile)
        self.mode_chip = label("", "chip")
        self.state_chip = label("", "chip")
        self.control_owner = label("", "muted")
        self.control_owner.setMinimumWidth(76)
        self.start = QPushButton("Start", objectName="primary")
        self.start.setIcon(icon("play", "#b6f6ff"))
        self.pause = QPushButton("Pause")
        self.pause.setIcon(icon("pause"))
        self.stop = QPushButton("Software stop", objectName="stop")
        self.stop.setIcon(icon("stop", "#ffe4e5"))
        self.stop.setToolTip("Send a software stop to the selected backend")
        self.manual = QCheckBox("Manual control")
        self.manual.setVisible(getattr(self.backend, "controls", False))
        if getattr(self.backend, "legacy", False):
            self.manual.toggled.connect(self.toggle_manual)
            self.stop.clicked.connect(lambda: self.backend.execute("stop"))
        if self.backend.interactive:
            self.start.clicked.connect(self.backend.start)
            self.pause.clicked.connect(self.backend.pause)
            self.stop.clicked.connect(self.backend.stop)
        alarms = QToolButton()
        alarms.setIcon(icon("Diagnostics"))
        alarms.setToolTip("Open diagnostics and alarms")
        alarms.clicked.connect(lambda: self.navigate("Diagnostics"))
        layout = row(branding, label("Workcell", "caption"), self.profile_box, self.mode_chip, self.state_chip,
                     self.control_owner, None, self.manual, alarms, self.start, self.pause, self.stop)
        layout.setContentsMargins(15, 5, 12, 6)
        bar.setLayout(layout)
        return bar

    def build_nav(self):
        self.nav = QFrame(objectName="nav")
        self.nav.setFixedWidth(186)
        self.nav_label = label("WORKSPACE", "caption")
        self.toggle = QToolButton()
        self.toggle.setIcon(icon("collapse"))
        self.toggle.setToolTip("Collapse or expand navigation")
        self.toggle.clicked.connect(self.toggle_sidebar)
        layout = column(row(self.nav_label, None, self.toggle), spacing=4)
        layout.setContentsMargins(9, 9, 9, 9)
        self.button_group = QButtonGroup(self)
        self.button_group.setExclusive(True)
        for name in PAGES:
            button = QPushButton("  " + name, checkable=True, objectName="navItem")
            button.setIcon(icon(name))
            button.setIconSize(QSize(18, 18))
            button.setToolTip(name)
            button.clicked.connect(lambda checked=False, target=name: self.navigate(target))
            layout.addWidget(button)
            self.button_group.addButton(button)
            self.nav_buttons[name] = button
        layout.addStretch()
        self.engineer = label("ENGINEER MODE", "caption")
        layout.addWidget(self.engineer)
        self.nav.setLayout(layout)
        return self.nav

    def build_footer(self):
        footer = QFrame(objectName="footer")
        footer.setMinimumHeight(30)
        self.foot = label("", "muted")
        self.time = label("", "mono")
        layout = row(self.foot, None, label(f"v{VERSION}", "caption"), self.time)
        layout.setContentsMargins(12, 3, 12, 3)
        footer.setLayout(layout)
        return footer

    def toggle_sidebar(self):
        self.collapsed = not self.collapsed
        self.nav.setFixedWidth(62 if self.collapsed else 186)
        for item in (self.nav_label, self.engineer):
            item.setVisible(not self.collapsed)
        for name, item in self.nav_buttons.items():
            item.setText("" if self.collapsed else "  " + name)

    def toggle_fullscreen(self):
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def navigate(self, name, role=None):
        if self.backend.interactive:
            self.backend.end_jog()
        page = self.pages[name]
        if getattr(self.backend, "legacy", False) and name not in ("Overview", "Cameras"):
            self.backend.camera(None, "RGB")
        self.stack.setCurrentWidget(page)
        self.nav_buttons[name].setChecked(True)
        if role and hasattr(page, "selector"):
            index = page.selector.findData(role)
            if index >= 0:
                page.selector.setCurrentIndex(index)
        page.refresh()
        if name == "Tasks":
            page.workflow.refresh()

    def update_profiles(self):
        b = self.backend
        self.profile_box.blockSignals(True)
        self.profile_box.clear()
        self.profile_box.addItems(list(b.profiles) if b.interactive else [b.profile.id])
        self.profile_box.setCurrentText(b.profile.id)
        self.profile_box.blockSignals(False)

    def toggle_manual(self, enabled):
        if enabled and QMessageBox.question(
                self, "Enable legacy control",
                "Confirm on-site authorization and end control in the old UI and automatic task runner.",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            enabled = False
        if enabled and getattr(self.backend, "managed", False):
            self.backend.request_manager("", "control")
        self.backend.arm_manual(enabled)
        self.refresh()

    def switch_profile(self, name):
        if name and self.backend.interactive and not self.backend.apply(name):
            self.update_profiles()

    def refresh(self):
        b = self.backend
        set_chip(self.mode_chip, b.mode, "cyan")
        set_chip(self.state_chip, b.state, status_tone(b.state))
        self.control_owner.setText(f"Owner: {b.owner}")
        self.profile_box.setEnabled(b.interactive and b.state not in ("Running", "Paused") and b.owner == "Free")
        self.start.setEnabled(b.interactive and b.state in ("Ready", "Paused") and b.owner in ("Free", "Task"))
        self.pause.setEnabled(b.interactive and b.state == "Running")
        legacy = getattr(b, "legacy", False)
        self.stop.setEnabled(b.interactive or (legacy and b.ready("stop")))
        self.stop.setToolTip("Send Mock software stop" if b.interactive else
                             "Request legacy robot stop" if legacy else "No stop endpoint in read-only mode")
        if legacy:
            self.manual.setEnabled(b.controls and b.task_status == "idle"
                                   and not getattr(b, "waypoint_busy", lambda: False)())
            self.manual.blockSignals(True)
            self.manual.setChecked(b.manual)
            self.manual.blockSignals(False)
        issues = (sum(d["state"] in ("Fault", "Failed") for d in b.manager_snapshot.get("devices", []))
                  if getattr(b, "managed", False)
                  else sum(v in ("Fault", "Offline", "Stale") for v in b.health.values()))
        age = b.age()
        age_text = f"{age*1000:.0f} ms" if age is not None else "N/A"
        self.foot.setText(f"{b.mode}    /    Receipt age: {age_text}    /    Control loop: N/A    /    Device issues: {issues}    /    Hardware E-stop: N/A")
        self.time.setText(strftime("%H:%M:%S"))

    def showEvent(self, event):
        super().showEvent(event)
        QTimer.singleShot(0, lambda: self.stack.currentWidget().refresh())

    def changeEvent(self, event):
        if (event.type() == QEvent.ActivationChange and not self.isActiveWindow()
                and getattr(self, "backend", None) is not None and self.backend.interactive):
            self.backend.end_jog()
        super().changeEvent(event)

    def closeEvent(self, event):
        if self.backend.interactive:
            self.backend.end_jog()
            self.backend.timer.stop()
        else:
            self.backend.close()
        super().closeEvent(event)


def models_path(argument):
    if argument:
        return Path(argument)
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("anyplug_description")) / "models"
    except (ImportError, LookupError):
        return Path("models")


def main(argv=None):
    parser = argparse.ArgumentParser(description="AnyPlug Control Center")
    parser.add_argument("--backend", choices=("mock", "ros", "legacy", "managed"), default="mock")
    parser.add_argument("--profile", default="mock_flexiv", help="Built-in fixture ID or Mock YAML path")
    parser.add_argument("--topic", default="/workcell_status/status")
    parser.add_argument("--enable-legacy-controls", action="store_true",
                        help="Expose explicit manual legacy control after on-site authorization")
    parser.add_argument("--models")
    parser.add_argument("--screenshots", type=Path, help="Capture actual Mock UI pages to this directory")
    parser.add_argument("--size", default="1540x920", help="Window size WIDTHxHEIGHT")
    if argv is None:
        argv = sys.argv[1:]
        if "--ros-args" in argv:
            first = argv.index("--ros-args")
            last = argv.index("--", first+1) if "--" in argv[first+1:] else len(argv)
            argv = argv[:first] + argv[last+1:]
    args = parser.parse_args(argv)
    if args.enable_legacy_controls and args.backend not in ("legacy", "managed"):
        parser.error("--enable-legacy-controls requires --backend legacy or managed")
    if args.screenshots and args.backend != "mock":
        parser.error("--screenshots requires the Mock backend")
    try:
        width, height = (int(value) for value in args.size.lower().split("x"))
    except ValueError:
        parser.error("--size must use WIDTHxHEIGHT")
    os.environ.setdefault("QT_AUTO_SCREEN_SCALE_FACTOR", "1")
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    app.setApplicationName("AnyPlug Control Center")
    app.setStyleSheet(QSS)
    if args.backend == "mock":
        backend = MockBackend()
        if args.profile in backend.profiles:
            if args.profile != backend.profile.id:
                backend.apply(args.profile)
        else:
            try:
                backend.import_profile(args.profile)
            except (OSError, ValueError) as error:
                parser.error(str(error))
    elif args.backend in ("legacy", "managed"):
        from .legacy import LegacyBackend
        backend = LegacyBackend(args.enable_legacy_controls, managed=args.backend == "managed")
    else:
        backend = RosBackend(args.topic)
    window = MainWindow(backend, models_path(args.models))
    window.resize(width, height)
    window.show()

    def quit_app(*_):
        window.close()
    signal.signal(signal.SIGINT, quit_app)
    signal.signal(signal.SIGTERM, quit_app)
    failures = []
    if args.screenshots:
        args.screenshots.mkdir(parents=True, exist_ok=True)
        for _ in range(90):
            backend.tick(dt=.08)
        backend.start()
        for _ in range(54):
            backend.tick(dt=.08)
        def capture(index=0):
            if index == len(PAGES):
                window.close()
                return
            if index == 1:
                backend.stop()
            elif index == 5:
                backend.command_line(True, .25)
            elif index == 6:
                backend.start()
                backend.tick(dt=4.8)
            elif index == 7:
                backend.stop()
                window.pages["Calibration"].capture()
                window.pages["Calibration"].capture()
            window.navigate(PAGES[index])
            QApplication.processEvents()
            if index == 0 and window.pages["Overview"].scene.pending is not None:
                QTimer.singleShot(130, lambda: capture(0))
                return
            path = args.screenshots / f"{SHOTS[index]}.png"
            if not window.grab().save(str(path)):
                failures.append(str(path))
            QTimer.singleShot(130, lambda: capture(index+1))
        QTimer.singleShot(170, capture)
    code = app.exec_()
    for path in failures:
        print(f"Screenshot failed: {path}", file=sys.stderr)
    return 1 if failures else code


if __name__ == "__main__":
    sys.exit(main())
