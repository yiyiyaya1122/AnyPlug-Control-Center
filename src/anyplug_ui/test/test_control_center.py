import os
import sys

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from anyplug_ui.app import MainWindow, PAGES, models_path
from anyplug_ui.backend import Backend, Device, Workcell
from anyplug_ui.theme import QSS


PULSA_JOINTS = tuple(f"J{i}" for i in range(1, 7))


class StationBackend(Backend):
    legacy = True
    managed = True
    manager_reply = pyqtSignal(str, str, bool, str)

    def __init__(self):
        super().__init__()
        self.profile = Workcell("all-in-one", (
            Device("arm_main", "arm", "dobot_pulsa7", "DOBOT", "ROS 2", PULSA_JOINTS),
            Device("tool_main", "tool", "RGI", "DH Robotics", "ROS 2",
                   capabilities=(("linear_axis", "Supported"), ("rotation_axis", "Supported"))),
            Device("cam_0", "camera", "D405 · cam_0", "RealSense", "ROS 2",
                   capabilities=(("rgb", "Supported"),)),
        ))
        self.health = {device.role: "Online" for device in self.profile.devices}
        self.joints = {"arm_main": [index / 10 for index in range(6)]}
        self.flange = {"arm_main": ("user0", "Rx,Ry,Rz °", (100.0, 20.0, 300.0, 1.0, 2.0, 3.0))}
        self.state, self.owner = "Ready", "Free"
        self.mode = "MANAGED"
        self.controls = True
        self.control_role = None
        self.robot_state_visible = False
        self.camera_sources = {}
        self.readbacks = {}
        self.manager_snapshot = {"devices": []}
        self.manager_busy = False
        self.pulsa_maintenance_reply = ""
        self.global_speed = 20
        self.task_message = ""
        self.task_active = False
        self.stop_calls = 0

    def ready(self, key):
        return key == "stop"

    def execute(self, key, payload=None):
        if key == "stop":
            self.stop_calls += 1
        return True

    def camera(self, role, stream):
        return None

    def set_control_page(self, page):
        self.control_role = "arm_main" if page == "Robot" else None

    def arm_model(self):
        return "dobot_pulsa7"

    def pulsa_global_speed(self):
        return self.global_speed

    def arm_control_reason(self):
        return ""

    def arm_readback(self, role):
        from anyplug_ui.backend import ArmReadback
        if not self.available(role):
            return super().arm_readback(role)
        return ArmReadback("unreported", "enabled_idle", "RobotMode 5", (0.1, 0.2, 0.3, 0.0, 0.0, 0.0),
                           "Joint-current estimate")

    def manager_connected(self):
        return False

    def managed_device(self, role):
        return None

    def request_manager(self, *args, **kwargs):
        return False

    def task_catalog(self):
        return ()

    def task_available(self):
        return False

    def task_busy(self):
        return False

    def task_ready(self):
        return False

    def start_task(self, task_id):
        return False

    def cancel_task(self):
        return None


@pytest.fixture(scope="session")
def app():
    app = QApplication.instance() or QApplication([])
    app.setStyle("Fusion")
    app.setStyleSheet(QSS)
    return app


@pytest.fixture
def system(app, monkeypatch):
    unhandled = []
    monkeypatch.setattr(sys, "excepthook", lambda kind, error, tb: unhandled.append(error))
    backend = StationBackend()
    window = MainWindow(backend, models_path(os.environ.get("ANYPLUG_TEST_MODELS")))
    window.resize(1280, 800)
    window.show()
    app.processEvents()
    yield window, backend
    window.close()
    window.deleteLater()
    app.processEvents()
    assert not unhandled


@pytest.mark.parametrize("size", [(1280, 800), (1366, 768), (1920, 1080), (2560, 1440)])
def test_window_navigation_and_theme(app, system, size):
    window, _ = system
    window.resize(*size)
    assert window.size().width() == size[0]
    for name in PAGES:
        QTest.mouseClick(window.nav_buttons[name], Qt.LeftButton)
        app.processEvents()
        assert window.stack.currentWidget() is window.pages[name]
        assert window.nav_buttons[name].isChecked()
    QTest.mouseClick(window.toggle, Qt.LeftButton)
    assert window.nav.width() == 62
    QTest.mouseClick(window.toggle, Qt.LeftButton)
    assert window.nav.width() == 186
    assert window.centralWidget().objectName() == "app"


def test_live_pages_use_ros_drivers_without_mock_controls(system):
    window, backend = system
    window.navigate("Robot")
    assert window.pages["Robot"].identity.text() == "DOBOT  /  PULSA 7"
    assert "Driver" not in window.pages["Robot"].identity.text()
    window.navigate("Cameras")
    cameras = window.pages["Cameras"]
    assert cameras.selector.count() == 1
    assert cameras.identity.text() == "RealSense  /  D405 · cam_0"
    assert "Driver" not in cameras.identity.text()
    assert "Mock" not in cameras.detail.text()
    window.navigate("End effector")
    assert "Mock" not in window.pages["End effector"].reason.text()
    window.navigate("Diagnostics")
    assert window.pages["Diagnostics"].devices.columnCount() == 2
    assert window.pages["Diagnostics"].devices.item(0, 1).text() == "Online"
    assert not hasattr(window, "profile_box")
    assert backend.profile.id == "all-in-one"


def test_robot_state_copies_ordered_radians_degrees_and_flange(app, system):
    window, backend = system
    window.navigate("Robot")
    page = window.pages["Robot"]
    panel = page.state_panel
    page.refresh()
    assert panel.readback_fields["rad"].text().split(",")[1] == "0.1"
    assert panel.readback_fields["speed"].text() == "20 %"
    for key in ("speed", "rad", "deg", "flange", "wrench"):
        QTest.mouseClick(panel.copy_buttons[key], Qt.LeftButton)
        assert app.clipboard().text() == panel.readback_fields[key].text()
        assert panel.copy_buttons[key].text() == "Copied"
        assert "\n" not in app.clipboard().text()
        if key != "speed":
            assert len(app.clipboard().text().split(",")) == 6
    field = panel.readback_fields["rad"]
    field.setFocus()
    QTest.keyClick(field, Qt.Key_A, Qt.ControlModifier)
    backend.joints["arm_main"][0] = -.12
    page.refresh()
    QTest.keyClick(field, Qt.Key_C, Qt.ControlModifier)
    assert app.clipboard().text() == field.text()
    assert panel.readback_fields["wrench"].text()
    backend.health["arm_main"] = "Offline"
    page.refresh()
    assert panel.status.text() == "Disconnected"
    assert not panel.copy_buttons["rad"].isEnabled()
    assert not panel.copy_buttons["flange"].isEnabled()
    assert not panel.copy_buttons["wrench"].isEnabled()
    assert panel.readback_fields["wrench"].text() == ""
    assert panel.readback_fields["speed"].text() == ""
    assert not panel.copy_buttons["speed"].isEnabled()


def test_installed_mesh_preview_renders_without_qt_errors(app, system):
    window, _ = system
    scene = window.pages["Overview"].scene
    if not (scene.models / "flexiv_rizon4" / "flexiv_rizon4.xml").is_file() and not (
            scene.models / "dobot_pulsa7").exists():
        pytest.skip("Model assets are not installed")
    window.navigate("Robot")
    scene = window.pages["Robot"].scene
    for _ in range(150):
        if scene.parts:
            break
        QTest.qWait(35)
    if not scene.parts:
        pytest.skip(scene.error or "Model assets are not installed")
    shot = scene.grab()
    assert not shot.isNull()
    assert shot.width() > 0


def test_scene_ignores_duplicate_stationary_feedback(system, app):
    window, _ = system
    window.navigate("Robot")
    scene = window.pages["Robot"].scene
    device = window.pages["Robot"].device()
    samples = [0.] * len(device.joint_names)
    scene.set_state(device, samples, "MANAGED")
    scene.frame_timer.stop()
    scene.set_state(device, samples, "MANAGED")
    assert not scene.frame_timer.isActive()
    scene.set_state(device, [.3, *samples[1:]], "MANAGED")
    assert scene.frame_timer.isActive()
    assert scene.moving


def test_robot_configure_lists_pulsa_and_dialog_text_is_light_on_dark(app):
    from anyplug_ui.managed import ConfigurationDialog, model_catalog

    models, notice = model_catalog({"models": {"flexiv_rizon4": {"kind": "arm", "label": "Flexiv Rizon 4", "fields": {}}}})
    dialog = ConfigurationDialog(models, {"label": "Primary robot", "kind": "arm"}, notice=notice)
    dialog.show()
    app.processEvents()
    labels = [dialog.model.itemText(i) for i in range(dialog.model.count())]
    assert "DOBOT PULSA 7" in labels
    assert "previous build" in notice
    assert "background: #121a22" in QSS and "QFrame#dialogCard" in QSS
    dialog.close()
    dialog.deleteLater()
    app.processEvents()
