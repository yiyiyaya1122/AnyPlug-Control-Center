import json

import numpy as np
import pytest
from PyQt5.QtCore import QObject, QPoint, QProcess, Qt, pyqtSignal
from PyQt5.QtGui import QImage
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from anyplug_ui.calibration_geometry import transform
from anyplug_ui.pages import Calibration
from anyplug_ui.tcp import PickView


def frame(color, width=640, height=400):
    image = QImage(width, height, QImage.Format_RGB32)
    image.fill(color)
    return image


def test_pick_view_maps_clicks_and_clears_on_resolution_change():
    app = QApplication.instance() or QApplication([])
    view = PickView()
    view.resize(640, 480)
    view.show()
    view.set_frame(frame(Qt.red))
    QTest.mouseClick(view, Qt.LeftButton, pos=QPoint(320, 10))
    assert view.center() is None
    QTest.mouseClick(view, Qt.LeftButton, pos=QPoint(382, 358))
    assert view.center() == (382, 318)
    QTest.mouseClick(view, Qt.LeftButton, pos=QPoint(200, 190))
    assert view.center() == (200, 150)
    QTest.keyClick(view, Qt.Key_Left)
    assert view.center() == (199, 150)
    view.set_frame(frame(Qt.blue).scaled(1280, 800))
    assert view.center() is None
    view.close()
    app.processEvents()


class Backend(QObject):
    inventory_changed = pyqtSignal()
    changed = pyqtSignal()
    camera_sources = {"cam_0": {"RGB": ("/cam_0/color/image_rect_raw", "sensor_msgs/msg/Image")}}
    site_profiles = {"arm_main": {"model": "dobot_pulsa7"}, "cam_0": {"model": "realsense_d405"}}
    legacy = True

    def arm_model(self):
        return "dobot_pulsa7"


def test_tcp_tab_requires_flange_confirmation_before_recording(monkeypatch):
    monkeypatch.delenv("ANYPLUG_HANDEYE_LAUNCHER", raising=False)
    app = QApplication.instance() or QApplication([])
    page = Calibration(Backend())
    assert page.tabs.tabText(0) == "Hand-eye"
    assert page.tabs.tabText(1) == "TCP"
    panel = page.tcp
    assert panel.port.value() == 8051
    assert page.handeye.port.value() == 8050
    assert panel.start.text() == "Start TCP"
    assert page.handeye.process.state() == QProcess.NotRunning
    assert panel.start.isEnabled()
    assert "Hand-eye" in panel.start.toolTip()
    panel.active = True
    panel.running = lambda: True
    panel.controls()
    assert not panel.confirm.isChecked()
    assert not panel.record.isEnabled()
    panel.confirm.setChecked(True)
    assert panel.record.isEnabled()
    panel.confirm.setChecked(False)
    assert not panel.record.isEnabled()
    page.tabs.setCurrentIndex(1)
    page.tabs.setCurrentIndex(0)
    assert panel.pending is None
    page.close()
    page.deleteLater()
    app.processEvents()


def test_attach_mount_updates_only_tcp_xyz(tmp_path):
    pytest.importorskip("rclpy")
    from anyplug_ui.calibration_server import attach_mount_to_result, catalog_results, load_result

    run = tmp_path / "run_a"
    run.mkdir()
    original = dict(
        run_id="run_a", calibration_mode="eye-in-hand", robot_reference_mode="flange",
        recommended_method="PARK", acceptance={"passed": True},
        camera_calibration=dict(image_width=640, image_height=400, camera_matrix=np.eye(3).tolist()),
        methods={"PARK": {"T_tcp_camera": transform(np.eye(3), [0.01, 0.0, 0.05]).tolist()}},
        tcp_to_flange_mount=dict(parent_frame="flange", child_frame="tcp",
                                 translation_mm_xyz=[146, 0, 175], orientation_rpy_deg=[0, 90, 0]),
    )
    (run / "handeye_result.json").write_text(json.dumps(original))
    other = tmp_path / "run_b"
    other.mkdir()
    (other / "handeye_result.json").write_text(json.dumps(dict(original, run_id="run_b")))
    saved = attach_mount_to_result(tmp_path, "run_a", dict(
        parent_frame="flange", child_frame="tcp",
        translation_mm_xyz=[145.0, 1.0, 174.0], orientation_rpy_deg=[0, 90, 0]))
    loaded = load_result(tmp_path, "run_a")
    assert loaded["methods"] == original["methods"]
    assert loaded["camera_calibration"] == original["camera_calibration"]
    assert loaded["tcp_to_flange_mount"]["translation_mm_xyz"] == [145.0, 1.0, 174.0]
    assert loaded["tcp_to_flange_mount"]["orientation_rpy_deg"] == [0, 90, 0]
    assert json.loads((other / "handeye_result.json").read_text())["run_id"] == "run_b"
    catalog = catalog_results(tmp_path)
    assert {item["run_id"] for item in catalog} == {"run_a", "run_b"}
    assert saved["tcp_to_flange_mount"]["parent_frame"] == "flange"
    old = dict(original, robot_reference_mode="tcp")
    (run / "handeye_result.json").write_text(json.dumps(old))
    with pytest.raises(ValueError, match="flange"):
        attach_mount_to_result(tmp_path, "run_a", dict(
            parent_frame="flange", child_frame="tcp",
            translation_mm_xyz=[1, 2, 3], orientation_rpy_deg=[0, 0, 0]))


def test_flexiv_flange_target_is_converted_with_live_tcp_offset():
    flange = transform(np.eye(3), [0.40, 0.10, 0.30])
    mount = transform(np.eye(3), [0.00, 0.00, 0.12])
    tcp = flange @ mount
    target = transform(np.eye(3), [0.42, 0.10, 0.30])
    command = target @ (np.linalg.inv(flange) @ tcp)
    np.testing.assert_allclose(command[:3, 3], [0.42, 0.10, 0.42])
    np.testing.assert_allclose(command, target @ mount)


def test_tcp_session_does_not_create_a_handeye_run(tmp_path):
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from anyplug_ui.calibration_server import CalibrationSession, parse_args

    args = parse_args(["--arm-model", "dobot_pulsa7", "--purpose", "tcp", "--port", "8051",
                       "--results-dir", str(tmp_path)])
    ros = SimpleNamespace(
        arm_model="dobot_pulsa7", color_topic="/cam_0/color/image_rect_raw",
        info_topic="/cam_0/color/camera_info", rectified=False,
        camera=lambda: (_ for _ in ()).throw(ValueError("no camera")),
        robot_status=lambda: (True, "fake robot"),
        motion_status=lambda: (True, "fake motion"),
        flange_snapshot=lambda: dict(ok=False, message="waiting", source="", frame="", mode="",
                                     received_at=0.0, T_base_flange=None),
        sample_mode=lambda: "",
    )
    session = CalibrationSession(ros, args)
    assert session.purpose == "tcp"
    assert session.directory == tmp_path
    assert session.status()["purpose"] == "tcp"
    assert list(tmp_path.glob("*")) == []


def test_tcp_http_session_is_read_only_and_serves_status(tmp_path):
    pytest.importorskip("rclpy")
    from http.server import ThreadingHTTPServer
    from threading import Thread
    from types import SimpleNamespace
    from urllib.request import Request, urlopen
    from anyplug_ui.calibration_server import CalibrationSession, SessionHandler, parse_args

    args = parse_args(["--arm-model", "dobot_pulsa7", "--purpose", "tcp", "--results-dir", str(tmp_path)])
    ros = SimpleNamespace(
        arm_model="dobot_pulsa7", color_topic="/cam_0/color/image_rect_raw",
        info_topic="/cam_0/color/camera_info", rectified=False,
        camera=lambda: (_ for _ in ()).throw(ValueError("no camera")),
        robot_status=lambda: (True, "fake robot"),
        motion_status=lambda: (True, "fake motion"),
        flange_snapshot=lambda: dict(ok=True, message="", source="/dobot_bringup_ros2/msg/FeedInfo",
                                     frame="flange", mode="5", received_at=0.0,
                                     T_base_flange=[[1, 0, 0, 0.4], [0, 1, 0, 0], [0, 0, 1, 0.3], [0, 0, 0, 1]]),
        sample_mode=lambda: "5",
    )
    server = ThreadingHTTPServer(("127.0.0.1", 0), SessionHandler)
    server.session = CalibrationSession(ros, args)
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        port = server.server_address[1]
        status = json.loads(urlopen(f"http://127.0.0.1:{port}/api/status", timeout=2).read())
        assert status["purpose"] == "tcp"
        assert status["flange"]["source"].endswith("FeedInfo")
        request = Request(f"http://127.0.0.1:{port}/api/capture", data=b"{}", method="POST")
        payload = json.loads(urlopen(request, timeout=2).read())
        assert payload["ok"] is False
        assert "read-only" in payload["message"]
    finally:
        server.shutdown()
        server.server_close()
