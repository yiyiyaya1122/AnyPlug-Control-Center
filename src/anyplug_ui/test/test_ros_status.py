"""Integration with the installed workcell_status executable. No device driver is launched."""
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from anyplug_ui.app import MainWindow, models_path
from anyplug_ui.backend import RosBackend


def wait_for(predicate, seconds=8):
    deadline = monotonic() + seconds
    while not predicate() and monotonic() < deadline:
        QTest.qWait(40)
    assert predicate()


def stop_group(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(4)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def test_deployed_ros_inventory(monkeypatch):
    pytest.importorskip("rclpy")
    pytest.importorskip("anyplug_interfaces.msg")
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    app = QApplication.instance() or QApplication([])
    core = Path(get_package_prefix("anyplug_core")) / "lib/anyplug_core/workcell_status"
    config = Path(get_package_share_directory("anyplug_bringup")) / "config/workcells"
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(180 + os.getpid() % 35))
    monkeypatch.setenv("ROS_DOMAIN_ID", env["ROS_DOMAIN_ID"])
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    backend = RosBackend("/workcell_status/status")
    window = MainWindow(backend, models_path(None))
    window.show()

    def launch(id_):
        return subprocess.Popen([str(core), "--ros-args", "-p", f"profile:={config / (id_ + '.yaml')}"],
                                start_new_session=True, env=env, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)

    process = launch("mock_flexiv")
    try:
        wait_for(lambda: backend.profile.id == "mock_flexiv")
        window.navigate("Robot")
        robot = window.pages["Robot"]
        assert len(robot.device().joint_names) == 7
        assert robot.state_panel.readback_fields["rad"].text() == ""
        assert not robot.state_panel.copy_buttons["rad"].isEnabled()
        assert not window.stop.isEnabled()
        assert backend.health["arm_main"] == "Configured"
        stop_group(process)
        wait_for(lambda: backend.state == "Stale", seconds=5)
        process = launch("mock_dobot")
        wait_for(lambda: backend.profile.id == "mock_dobot")
        assert len(robot.device().joint_names) == 6
        assert backend.health["arm_main"] == "Configured"
    finally:
        stop_group(process)
        window.close()
        app.processEvents()
