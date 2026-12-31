from math import pi
from time import monotonic
from types import SimpleNamespace
from PyQt5.QtWidgets import QApplication
from anyplug_ui.aubo_control import AuboPanel
from anyplug_ui.backend import Device
from anyplug_ui.legacy import LegacyBackend, discover_services
from anyplug_ui.i18n import translated


def test_aubo_editor_keeps_local_targets_separate(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    device = Device("arm_main", "arm", "aubo_is7")
    panel = AuboPanel(tmp_path)
    sample = dict(address="192.168.10.101", variant="P0", model="aubo_iS7",
                  simulation=False, position=[pi/2]*6, tcp=[.15]*6,
                  mode="PowerOff", safety="RobotEmergencyStop")
    assert not panel.joints.use.isEnabled()
    panel.update_sample(device, sample)
    assert panel.joints.line.text() == panel.tcp.line.text() == ""
    assert panel.joints.line.placeholderText() == "j1, j2, j3, j4, j5, j6"
    assert panel.tcp.line.placeholderText() == "x, y, z, rx, ry, rz"
    panel.tcp.use.click()
    assert panel.tcp.values()[0] == 150
    assert panel.tcp.values()[-1] == .15
    panel.joints.line.setText("90,12.34,90,90,90,90")
    panel.update_sample(device, sample)
    assert panel.joints.values()[1] == 12.34 and sample["position"][1] == pi/2
    panel.joints.use.click()
    assert panel.joints.values()[1] == 90
    assert all(not b.isEnabled() for b in (panel.power, panel.enable))
    assert panel.joints.move.isEnabled() and panel.tcp.move.isEnabled()
    assert "Manual commands disabled" in panel.tcp.status.text()
    panel.tcp.move.click()
    assert "Manual commands disabled" in panel.result.text()
    assert not any(b.isEnabled() for b in panel.nudges.values())
    panel.tcp.line.clear()
    panel.update_sample(device, sample)
    assert panel.tcp.line.text() == ""
    panel.update_sample(device, None)
    assert not panel.tcp.use.isEnabled()
    assert panel.joints.values()[1] == 90
    panel.update_sample(device, dict(sample, simulation=True))
    assert panel.mode.text() == "Offline"
    panel.close()


def test_aubo_cannot_invoke_legacy_services(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    monkeypatch.setattr("anyplug_ui.legacy.site_machine_profiles", lambda: {"arm_main":{"model":"aubo_is7"}})
    b = LegacyBackend(controls=True, managed=True)
    try:
        b.task_status = "idle"
        b.endpoints = {"joint", "pose", "delta", "flexiv_enable", "pulsa_enable", "stop"}
        assert not any(b.ready(key) for key in b.endpoints)
        assert not b.task_ready()
        assert discover_services({}, "aubo_is7") == {}
    finally:
        b.close()


def test_aubo_controls_stay_clickable_while_command_runs(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv("ANYPLUG_AUBO_MANUAL", "true")

    class Backend:
        managed = legacy = True
        manager_busy = False
        manager_time = monotonic()
        aubo_command_active = False

        def available(self, name):
            return name == "arm_main"

        def managed_device(self, name):
            return {"state": "Ready", "age_ms": 0,
                    "active": {"model": "aubo_is7",
                               "configuration": {"address": "192.168.10.101"}}}

    backend = Backend()
    panel = AuboPanel(tmp_path, backend=backend)
    sample = dict(address="192.168.10.101", variant="P0", model="aubo_iS7",
                  simulation=False, position=[0.1]*6, tcp=[.15]*6,
                  mode="Running", safety="Normal", operational_mode="Manual",
                  handguide=False, speed_fraction=0.2)
    panel.update_sample(Device("arm_main", "arm", "aubo_is7"), sample)
    panel.joints.line.setText("0, 0, 0, 0, 0, 0")
    panel.tcp.line.setText("0, 0, 0, 0, 0, 0")
    panel.command = SimpleNamespace(req=SimpleNamespace(action="MoveL"))
    backend.manager_time = monotonic()
    panel.refresh_actions()
    assert all(button.isEnabled() for button in
               (panel.mode_select, panel.set_speed, panel.joints.move,
                panel.tcp.move, panel.nudges[0, 1]))
    monkeypatch.setattr(panel, "make_request", lambda *args: (_ for _ in ()).throw(
        AssertionError("duplicate request must not be sent")))
    panel.tcp.move.click()
    assert panel.result.text() == "Command in progress · repeat request not sent."
    panel.nudges[0, 1].click()
    assert panel.result.text() == "Command in progress · repeat request not sent."
    panel.close()


def test_aubo_robot_state_panel_displays_tcp_wrench_when_available(monkeypatch):
    from anyplug_ui.robot_state import RobotStatePanel

    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    monkeypatch.setattr("anyplug_ui.legacy.site_machine_profiles", lambda: {"arm_main": {"model": "aubo_is7"}})
    backend = LegacyBackend(controls=False, managed=True)
    panel = RobotStatePanel(backend)
    device = Device("arm_main", "arm", "aubo_is7")
    try:
        base_sample = dict(
            address="192.168.10.101", variant="P0", model="aubo_iS7", simulation=False,
            mode="Running", safety="Normal", operational_mode="Manual", handguide=False,
            speed_fraction=0.5, position=[0.1] * 6, velocity=[0.0] * 6, tcp=[0.3, -0.1, 0.4, 0.1, 0.2, 0.3],
        )
        backend.health["arm_main"] = "Online"
        backend.joints["arm_main"] = tuple(base_sample["position"])
        backend.manager_time = monotonic()

        # Without force sensor -> Feedback unavailable / empty readback
        backend.manager_snapshot = {"aubo": dict(base_sample, has_tcp_force_sensor=False)}
        panel.refresh("arm_main", base_sample["position"])
        assert "Feedback unavailable" in panel.wrench_source.text()
        assert panel.readback_fields["wrench"].text() == ""
        assert not panel.copy_buttons["wrench"].isEnabled()

        # With embedded 6-axis force sensor -> live values displayed and copyable
        backend.manager_snapshot = {
            "aubo": dict(base_sample, has_tcp_force_sensor=True, tcp_force_sensor="embedded",
                         tcp_force=[-10.702, 0.584, -13.242, 0.820, 0.477, -0.635])
        }
        panel.refresh("arm_main", base_sample["position"])
        assert "Embedded F/T sensor" in panel.wrench_source.text()
        assert panel.readback_fields["wrench"].text() == "-10.702,0.584,-13.242,0.82,0.477,-0.635"
        assert panel.copy_buttons["wrench"].isEnabled()
    finally:
        panel.close()
        backend.close()


def test_aubo_speed_labels_distinguish_selected_and_applied(tmp_path):
    app = QApplication.instance() or QApplication([])
    panel = AuboPanel(tmp_path)
    assert "20 %" in panel.global_speed_hint.text()
    assert "1–100 %" in panel.global_speed_hint.text()
    assert "0.5–5 °/s" in panel.joints.speed_hint.text()
    assert "1–4300 mm/s" in panel.tcp.speed_hint.text()
    panel.tcp.speed.setValue(250)
    assert "250 mm/s" in panel.tcp.speed_hint.text()
    sample = dict(address="192.168.10.101", variant="P0", model="aubo_iS7",
                  simulation=False, position=[0.1]*6, tcp=[.15]*6,
                  mode="Running", safety="Normal", operational_mode="Manual",
                  handguide=False, speed_fraction=0.5)
    panel.update_sample(Device("arm_main", "arm", "aubo_is7"), sample)
    assert panel.fraction_feedback.text() == "Controller applied · 50 %"
    assert translated(panel.global_speed_hint.text(), "zh").startswith("设定值 · ")
    assert translated(panel.fraction_feedback.text(), "zh") == "控制柜已应用 · 50 %"
    panel.close()
