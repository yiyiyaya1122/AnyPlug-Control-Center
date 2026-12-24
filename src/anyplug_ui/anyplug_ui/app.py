import argparse
import os
from pathlib import Path
import signal
import sys
from time import strftime

from PyQt5.QtCore import QSize, QTimer
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QFrame, QMainWindow, QPushButton, QStackedWidget,
    QToolButton, QWidget,
)

from .pages import Calibration, Cameras, Conveyor, Diagnostics, Force, Overview, Robot, Settings, Tasks, Tool
from .theme import QSS, icon
from .widgets import column, label, row, set_chip, status_tone

VERSION = "0.1.0"
PAGES = ("Overview", "Robot", "End effector", "Cameras", "Force / Torque", "Conveyor",
         "Tasks", "Calibration", "Diagnostics", "Settings")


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
        backend.changed.connect(self.refresh)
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
        self.state_chip = label("", "chip")
        self.stop = QPushButton("Stop robot", objectName="stop")
        self.stop.setIcon(icon("stop", "#ffe4e5"))
        if getattr(self.backend, "legacy", False):
            self.stop.clicked.connect(lambda: self.backend.execute("stop"))
        layout = row(branding, self.state_chip, None, self.stop)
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
        if getattr(self.backend, "legacy", False):
            self.backend.set_control_page(name)
        if name == "Tasks" and hasattr(page, "workflow"):
            page.workflow.refresh()

    def refresh(self):
        b = self.backend
        set_chip(self.state_chip, b.state, status_tone(b.state))
        legacy = getattr(b, "legacy", False)
        self.stop.setEnabled(legacy and b.ready("stop"))
        self.stop.setToolTip("Request a robot stop" if self.stop.isEnabled() else "Robot stop service unavailable")
        issues = (sum(d["state"] in ("Fault", "Failed") for d in b.manager_snapshot.get("devices", []))
                  if getattr(b, "managed", False)
                  else sum(v in ("Fault", "Offline", "Stale") for v in b.health.values()))
        age = b.age()
        age_text = f"{age*1000:.0f} ms" if age is not None else "N/A"
        self.foot.setText(f"Receipt age: {age_text}    /    Control loop: N/A    /    Device issues: {issues}    /    Hardware E-stop: N/A")
        self.time.setText(strftime("%H:%M:%S"))

    def showEvent(self, event):
        super().showEvent(event)
        QTimer.singleShot(0, lambda: self.stack.currentWidget().refresh())

    def closeEvent(self, event):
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
    parser.add_argument("--models")
    parser.add_argument("--size", default="1540x920", help="Window size WIDTHxHEIGHT")
    if argv is None:
        argv = sys.argv[1:]
        if "--ros-args" in argv:
            first = argv.index("--ros-args")
            last = argv.index("--", first+1) if "--" in argv[first+1:] else len(argv)
            argv = argv[:first] + argv[last+1:]
    args = parser.parse_args(argv)
    try:
        width, height = (int(value) for value in args.size.lower().split("x"))
    except ValueError:
        parser.error("--size must use WIDTHxHEIGHT")
    os.environ.setdefault("QT_AUTO_SCREEN_SCALE_FACTOR", "1")
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    app.setApplicationName("AnyPlug Control Center")
    app.setStyleSheet(QSS)
    from .legacy import LegacyBackend
    backend = LegacyBackend(True, managed=True)
    window = MainWindow(backend, models_path(args.models))
    window.resize(width, height)
    window.show()

    def quit_app(*_):
        window.close()
    signal.signal(signal.SIGINT, quit_app)
    signal.signal(signal.SIGTERM, quit_app)
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
