import os
import shutil
import signal
import sys
from time import monotonic, sleep

import pytest

from anyplug_device_manager.supervisor import Supervisor
from anyplug_device_manager.tmux_runner import TmuxRunner


@pytest.fixture
def runner(tmp_path, monkeypatch):
    if not shutil.which("tmux"):
        pytest.skip("tmux is not installed")
    monkeypatch.delenv("TMUX", raising=False)
    monkeypatch.setenv("TMUX_TMPDIR", str(tmp_path))
    TmuxRunner.tmux("-f", "/dev/null", "new-session", "-d", "-s", "anyplug_test", "sleep", "infinity")
    try:
        yield TmuxRunner("anyplug_test")
    finally:
        TmuxRunner.tmux("kill-server", check=False)


def wait_for(predicate):
    deadline = monotonic() + 6
    while monotonic() < deadline:
        if predicate():
            return
        sleep(.05)
    pytest.fail("Timed out waiting for tmux driver state")


def test_tmux_stop_restart_and_logs(runner, tmp_path):
    def command(_role, profile):
        serial = profile["configuration"]["serial"]
        return (sys.executable, "-u", "-c", "import sys, time; print(sys.argv[1]); time.sleep(60)", serial)

    manager = Supervisor(tmp_path / "devices.json", tmp_path / "logs", launcher=command, process_runner=runner)
    role = "cam_0"
    manager.save(role, "realsense_d405", {"serial": "123"})
    assert manager.autostart({})[0][:2] == (role, True)
    state = manager.runtimes[role]
    first = state.process
    wait_for(lambda: "123" in manager.log_tail(role))
    manager.monitor(role, True, (monotonic(), True, "Image received"))
    assert state.state == "Ready"

    manager.save(role, "realsense_d405", {"serial": "456"})
    manager.stop(role, restart=True)
    wait_for(lambda: first.poll() is not None)
    manager.monitor(role, True, None)
    assert state.state == "Restarting"
    manager.monitor(role, False, None)
    assert state.state == "Starting"
    assert state.process.pane == first.pane
    assert state.process.pid != first.pid
    wait_for(lambda: "456" in manager.log_tail(role))

    manager.stop(role)
    wait_for(lambda: state.process.poll() is not None)
    manager.monitor(role, False, None)
    assert state.state == "Stopped"


def test_tmux_preserves_an_immediate_driver_failure(runner, tmp_path):
    log = tmp_path / "failure.log"
    process = runner("cam_0", (sys.executable, "-c", "import sys; print('failed'); sys.exit(7)"), log)
    wait_for(lambda: log.is_file() and log.read_text().count("failed") >= 2)
    assert process.poll() is None
    assert "Process exited with code 7" in log.read_text()
    os.killpg(process.pid, signal.SIGTERM)
    wait_for(lambda: process.poll() is not None)


def test_tmux_reuses_an_existing_role_window_after_manager_restart(runner, tmp_path):
    log = tmp_path / "reuse.log"
    first = runner("cam_0", (sys.executable, "-u", "-c", "import time; print('ready', flush=True); time.sleep(60)"), log)
    wait_for(lambda: log.is_file() and "ready" in log.read_text())
    restarted = TmuxRunner("anyplug_test")
    second = restarted("cam_0", (sys.executable, "-u", "-c", "import time; print('again', flush=True); time.sleep(60)"), log)
    assert second.pane == first.pane
    assert second.pid == first.pid
    windows = runner.tmux("list-windows", "-t", runner.session, "-F", "#{window_name}").stdout.split()
    assert windows.count("cam_0") == 1


def test_tmux_ctrl_c_and_ctrl_backslash_restart_the_driver(runner, tmp_path):
    log = tmp_path / "restart.log"
    process = runner("cam_0", (sys.executable, "-u", "-c",
                               "import time; print('ready', flush=True); time.sleep(60)"), log)
    wait_for(lambda: log.is_file() and "ready" in log.read_text())
    first = log.read_text().count("ready")
    os.killpg(process.pid, signal.SIGINT)
    wait_for(lambda: log.read_text().count("ready") > first)
    assert process.poll() is None
    second = log.read_text().count("ready")
    os.killpg(process.pid, signal.SIGQUIT)
    wait_for(lambda: log.read_text().count("ready") > second)
    assert process.poll() is None
    os.killpg(process.pid, signal.SIGTERM)
    wait_for(lambda: process.poll() is not None)


def test_realsense_dds_profile_is_scoped_to_the_camera(monkeypatch):
    from pathlib import Path
    from xml.etree import ElementTree
    from anyplug_device_manager.tmux_runner import driver_environment

    argv = ["ros2", "launch", "realsense2_camera", "rs_launch.py", "camera_name:=cam_0"]
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        monkeypatch.delenv(key, raising=False)
    assert driver_environment(["ros2", "launch", "dobot_bringup", "dobot_bringup_ros2.launch.py"]) is None
    path = Path(driver_environment(argv)["FASTRTPS_DEFAULT_PROFILES_FILE"])
    root = ElementTree.parse(path)
    assert root.findtext(".//{*}segment_size") == str(16 * 1024 * 1024)
    assert {item.text for item in root.findall(".//{*}type")} == {"SHM", "UDPv4"}
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        monkeypatch.setenv(key, "/custom.xml")
        assert driver_environment(argv) is None
        monkeypatch.delenv(key)
