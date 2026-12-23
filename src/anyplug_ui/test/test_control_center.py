import os
import sys

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from anyplug_ui.app import MainWindow, PAGES, models_path
from anyplug_ui.backend import MockBackend, STEPS, read_profile, save_profile
from anyplug_ui.theme import QSS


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
    backend = MockBackend(interval=0)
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


def test_workcell_changes_joint_camera_tool_and_force_controls(system):
    window, backend = system
    window.navigate("Robot")
    assert len(window.pages["Robot"].state_panel.readback_fields["rad"].text().split(",")) == 7
    window.navigate("Cameras")
    cameras = window.pages["Cameras"]
    assert cameras.selector.count() == 2
    assert cameras.tabs.isTabEnabled(1)
    cameras.selector.setCurrentIndex(cameras.selector.findData("camera_global"))
    assert not cameras.tabs.isTabEnabled(1)
    window.navigate("Force / Torque")
    assert window.pages["Force / Torque"].selector.count() == 2
    assert backend.apply("mock_dobot")
    window.navigate("Robot")
    assert len(window.pages["Robot"].state_panel.readback_fields["rad"].text().split(",")) == 6
    window.navigate("Cameras", "camera_wrist")
    assert not cameras.tabs.isTabEnabled(1)
    tool = window.pages["End effector"]
    window.navigate("End effector")
    assert tool.target.isHidden()
    assert backend.apply("mock_sim_fixture")
    assert window.profile_box.currentText() == "mock_sim_fixture"
    assert tool.open.text() == "Vacuum off"
    assert backend.command_tool("tool_main", 1)
    assert "100%" in tool.value.text()


def test_robot_state_copies_ordered_radians_degrees_and_flange(app, system):
    window, backend = system
    window.navigate("Robot")
    page = window.pages["Robot"]
    panel = page.state_panel
    for profile, count in (("mock_flexiv", 7), ("mock_dobot", 6)):
        assert backend.apply(profile)
        backend.joints["arm_main"] = [index / 10 for index in range(count)]
        page.refresh()
        assert panel.readback_fields["rad"].text().split(",")[1] == "0.1"
        for key in ("rad", "deg", "flange"):
            QTest.mouseClick(panel.copy_buttons[key], Qt.LeftButton)
            assert app.clipboard().text() == panel.readback_fields[key].text()
            assert "\n" not in app.clipboard().text()
            assert len(app.clipboard().text().split(",")) == (3 if key == "flange" else count)
        field = panel.readback_fields["rad"]
        field.setFocus()
        QTest.keyClick(field, Qt.Key_A, Qt.ControlModifier)
        backend.joints["arm_main"][0] = -.12
        page.refresh()
        QTest.keyClick(field, Qt.Key_C, Qt.ControlModifier)
        assert app.clipboard().text() == field.text()
        backend.tick(.1)
        assert all(value.text() != "—" for value in panel.wrench_values)
        assert len({value.geometry().center().y() for value in panel.wrench_values}) == 1
    backend.inject("arm_main", "Offline")
    assert panel.status.text() == "Disconnected"
    assert not panel.copy_buttons["rad"].isEnabled()
    assert not panel.copy_buttons["flange"].isEnabled()
    assert all(value.text() == "—" for value in panel.wrench_values)


def test_hold_jog_releases_and_control_conflict_rejects(system):
    window, backend = system
    window.navigate("Robot")
    button = window.pages["Robot"].jog_buttons[1]
    initial = backend.joints["arm_main"][0]
    QTest.mousePress(button, Qt.LeftButton)
    backend.tick(.2)
    assert backend.owner == "Manual"
    assert backend.joints["arm_main"][0] > initial
    QTest.mouseRelease(button, Qt.LeftButton)
    assert backend.owner == "Free"
    assert backend.conflict(True)
    assert not button.isEnabled()
    assert not backend.start()
    assert not backend.begin_jog("arm_main", 0, 1)
    assert backend.conflict(False)
    assert backend.begin_jog("arm_main", 0, -1)
    window.navigate("Overview")
    assert backend.owner == "Free" and backend.jogging is None


def test_task_pause_stop_fault_and_force_updates(system):
    window, backend = system
    window.navigate("Tasks")
    page = window.pages["Tasks"]
    QTest.mouseClick(page.run, Qt.LeftButton)
    backend.tick(5)
    assert 0 < backend.step < len(STEPS)
    assert backend.force_history["ft_external"][-1][1][2] > 8.
    QTest.mouseClick(page.pause, Qt.LeftButton)
    old = backend.elapsed
    backend.tick(1)
    assert backend.elapsed == old and backend.state == "Paused"
    assert not backend.apply("mock_dobot")
    QTest.mouseClick(window.stop, Qt.LeftButton)
    assert backend.state == "Ready" and backend.step == -1 and backend.owner == "Free"
    assert "stop acknowledged" in backend.events[-1][-1]
    for result in ("Offline", "Fault", "Stale"):
        assert backend.inject("arm_main", result)
        assert backend.state == "Fault"
        assert not page.run.isEnabled()
        assert backend.inject("arm_main", "Online")
        assert page.run.isEnabled()
    assert backend.start()
    backend.tick(8)
    assert backend.cycles == 1 and backend.state == "Ready"


def test_profile_roundtrip_and_reject_real(system, tmp_path):
    _, backend = system
    exported = tmp_path / "workcell.yaml"
    save_profile(exported, backend.profile)
    assert read_profile(exported) == backend.profile
    assert backend.import_profile(exported)
    text = exported.read_text()
    exported.write_text(text.replace("mode: mock", "mode: real"))
    with pytest.raises(ValueError):
        read_profile(exported)


def test_histories_are_bounded_and_device_switch_releases_session(system):
    window, backend = system
    for _ in range(1600):
        backend.tick(.08)
    for _ in range(420):
        backend.log("INFO", "test", "test", "event")
    assert all(len(history) <= 150 for history in backend.force_history.values())
    assert len(backend.events) == 400
    assert backend.begin_jog("arm_main", 0, 1)
    window.navigate("Cameras")
    assert backend.owner == "Free"
    assert backend.apply("mock_dobot")
    assert len(backend.joints["arm_main"]) == 6

def test_installed_mesh_preview_renders_without_qt_errors(app, system):
    window, _ = system
    scene = window.pages["Overview"].scene
    if not (scene.models / "flexiv_rizon4" / "flexiv_rizon4.xml").is_file():
        pytest.skip("Model assets are not installed")
    for _ in range(150):
        if scene.parts:
            break
        QTest.qWait(35)
    assert scene.parts, scene.error
    shot = scene.grab()
    assert not shot.isNull()
    assert shot.width() > 0


def test_scene_ignores_duplicate_stationary_feedback(system, app):
    window, _ = system
    window.navigate("Robot")
    scene = window.pages["Robot"].scene
    device = window.pages["Robot"].device()
    samples = [0.] * len(device.joint_names)
    scene.set_state(device, samples, "MOCK")
    scene.frame_timer.stop()
    scene.set_state(device, samples, "MOCK")
    assert not scene.frame_timer.isActive()
    scene.set_state(device, [.3, *samples[1:]], "MOCK")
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
    assert "background: #121a22" in QSS and "QMessageBox QLabel" in QSS
    dialog.close()
    dialog.deleteLater()
    app.processEvents()
