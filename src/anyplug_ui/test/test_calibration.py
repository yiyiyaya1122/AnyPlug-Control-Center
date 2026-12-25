import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from anyplug_ui.calibration_geometry import CircleGrid, solve, transform


def test_circle_grid_pose_on_projected_target():
    grid = CircleGrid()
    K = np.array([[650., 0, 320.], [0, 650., 240.], [0, 0, 1.]])
    points, _ = cv2.projectPoints(grid.object_points(), np.array([0.1, -0.07, 0.1]),
                                   np.array([-0.09, -0.035, 0.38]), K, np.zeros(5))
    image = np.full((480, 640, 3), 255, np.uint8)
    for x, y in np.rint(points.reshape(-1, 2)).astype(int):
        cv2.circle(image, (x, y), 8, (0, 0, 0), -1)
    target, centers, rms = grid.estimate(image, K, np.zeros(5))
    assert len(centers) == 20
    assert rms < 0.5
    np.testing.assert_allclose(target[:3, 3], [-0.09, -0.035, 0.38], atol=0.002)


@pytest.mark.parametrize("mode,key", [("eye-in-hand", "T_tcp_camera"), ("eye-to-hand", "T_base_camera")])
def test_solvers_recover_transform(mode, key):
    expected = transform(Rotation.from_euler("xyz", [7, -13, 14], degrees=True).as_matrix(),
                         [0.045, -0.027, 0.08])
    fixed = transform(Rotation.from_euler("xyz", [17, 8, -14], degrees=True).as_matrix(),
                      [0.38, 0.12, 0.47])
    samples = []
    rng = np.random.default_rng(16)
    for _ in range(18):
        robot = transform(Rotation.from_rotvec(rng.uniform(-0.4, 0.4, 3)).as_matrix(),
                          rng.uniform(-0.12, 0.12, 3))
        camera = (np.linalg.inv(expected) @ np.linalg.inv(robot) @ fixed if mode == "eye-in-hand"
                  else np.linalg.inv(expected) @ robot @ fixed)
        samples.append({"T_base_tcp": robot, "T_camera_target": camera})
    result = solve(samples, mode)
    np.testing.assert_allclose(result["methods"][result["recommended_method"]][key], expected, atol=1e-8)
    with pytest.raises(ValueError, match="two rotation axes"):
        solve([samples[0]] * 15, mode)


def test_pulsa_feedback_needs_explicit_user_and_tool_zero():
    pytest.importorskip("rclpy")
    from anyplug_ui.calibration_ros import decode_pulsa_feedback

    feedback = dict(robot_mode=5, controller_timer=1, tool_vector_actual=[400, -35, 285, 10, 20, 30])
    assert decode_pulsa_feedback(json.dumps(feedback), 5).pose is None
    feedback.update(userCoordinate=0, toolCoordinate=1)
    assert decode_pulsa_feedback(json.dumps(feedback), 5).pose is None
    feedback["toolCoordinate"] = 0
    pose = decode_pulsa_feedback(json.dumps(feedback), 5).pose
    np.testing.assert_allclose(pose.matrix[:3, 3], [0.400, -0.035, 0.285])
    expected_rotation = Rotation.from_euler("ZYX", [30, 20, 10], degrees=True).as_matrix()
    np.testing.assert_allclose(pose.matrix[:3, :3], expected_rotation)


def test_padded_rgb_image_decoding():
    pytest.importorskip("rclpy")
    from anyplug_ui.calibration_server import bgr_frame

    image = SimpleNamespace(encoding="rgb8", width=1, height=2, step=4, data=bytearray([3, 2, 1, 19, 6, 5, 4, 29]))
    np.testing.assert_array_equal(bgr_frame(image), [[[1, 2, 3]], [[4, 5, 6]]])


def test_calibration_panel_selects_pulsa_without_an_external_launcher(monkeypatch):
    from PyQt5.QtCore import QObject, pyqtSignal
    from PyQt5.QtWidgets import QApplication
    from anyplug_ui.pages import Calibration

    monkeypatch.delenv("ANYPLUG_HANDEYE_LAUNCHER", raising=False)
    app = QApplication.instance() or QApplication([])

    class Backend(QObject):
        inventory_changed = pyqtSignal()
        changed = pyqtSignal()
        camera_sources = {
            "cam_0": {"RGB": ("/cam_0/color/image_rect_raw", "sensor_msgs/msg/Image")},
            "cam_1": {"RGB": ("/cam_1/color/image_rect_raw", "sensor_msgs/msg/Image")},
        }
        site_profiles = {
            "arm_main": {"model": "flexiv_rizon4"},
            "cam_0": {"model": "realsense_d405"},
            "cam_1": {"model": "realsense_d405"},
        }
        legacy = True

        def arm_model(self):
            return "flexiv_rizon4"

    backend = Backend()
    page = Calibration(backend)
    page.refresh()
    panel = page.handeye
    assert panel.arm.currentText() == "Flexiv Rizon 4"
    assert panel.arm_model() == "flexiv_rizon4"
    assert [panel.camera.itemText(i) for i in range(panel.camera.count())] == ["cam_0", "cam_1"]
    assert panel.camera.currentData() == "cam_0"
    assert panel.image.text() == "/cam_0/color/image_rect_raw"
    assert panel.info.text() == "/cam_0/color/camera_info"
    assert panel.image.isReadOnly() and panel.info.isReadOnly()
    panel.camera.setCurrentIndex(panel.camera.findData("cam_1"))
    assert panel.image.text() == "/cam_1/color/image_rect_raw"
    assert panel.info.text() == "/cam_1/color/camera_info"
    panel.arm.setCurrentIndex(panel.arm.findData("dobot_pulsa7"))
    assert panel.arm.currentText() == "Dobot Pulsa7"
    assert panel.arm_model() == "dobot_pulsa7"
    assert panel.start.isEnabled()
    assert not panel.fields.isHidden()
    assert not panel.session.isHidden()
    assert (panel.cols.value(), panel.rows.value()) == (4, 5)
    assert panel.sampling.currentData() == "manual"
    assert panel.sampling_panel.isHidden()
    assert not panel.actions["detect"].isHidden()
    assert panel.actions["record_seed"].isHidden()
    page.close()
    page.deleteLater()
    app.processEvents()


def test_calibration_panel_defaults_to_machine_yaml_dobot_and_cameras(monkeypatch):
    from PyQt5.QtCore import QObject, pyqtSignal
    from PyQt5.QtWidgets import QApplication
    from anyplug_ui.handeye import camera_stream_topics
    from anyplug_ui.pages import Calibration

    monkeypatch.delenv("ANYPLUG_HANDEYE_LAUNCHER", raising=False)
    app = QApplication.instance() or QApplication([])

    class Backend(QObject):
        inventory_changed = pyqtSignal()
        changed = pyqtSignal()
        camera_sources = {
            "cam_0": {"RGB": ("/cam_0/color/image_rect_raw/compressed", "sensor_msgs/msg/CompressedImage")},
        }
        site_profiles = {
            "arm_main": {"model": "dobot_pulsa7"},
            "cam_0": {"model": "realsense_d405"},
            "cam_1": {"model": "realsense_d405"},
        }
        legacy = True

        def arm_model(self):
            return "dobot_pulsa7"

    backend = Backend()
    page = Calibration(backend)
    panel = page.handeye
    assert panel.arm.currentText() == "Dobot Pulsa7"
    assert panel.arm_model() == "dobot_pulsa7"
    assert [panel.camera.itemData(i) for i in range(panel.camera.count())] == ["cam_0", "cam_1"]
    assert camera_stream_topics(backend, "cam_0") == (
        "/cam_0/color/image_rect_raw", "/cam_0/color/camera_info")
    assert panel.image.text() == "/cam_0/color/image_rect_raw"
    panel.camera.setCurrentIndex(panel.camera.findData("cam_1"))
    assert panel.image.text() == "/cam_1/color/image_rect_raw"
    assert panel.info.text() == "/cam_1/color/camera_info"
    page.close()
    page.deleteLater()
    app.processEvents()


@pytest.mark.parametrize("sampling_mode,mounting,label", [
    ("semi-auto", "eye-in-hand", "Semi-Auto · Eye in hand"),
    ("semi-auto", "eye-to-hand", "Semi-Auto · Eye to hand"),
    ("auto", "eye-in-hand", "Auto · Eye in hand"),
    ("auto", "eye-to-hand", "Auto · Eye to hand"),
])
def test_sequence_planning_for_each_mode_and_mounting(sampling_mode, mounting, label):
    from anyplug_ui.calibration_sequence import SequenceController, SequenceUnavailable, strategy_for

    strategy = strategy_for(sampling_mode, mounting)
    assert strategy.label() == label
    controller = SequenceController(sampling_mode, mounting)
    assert controller.status()["sampling_mode"] == sampling_mode
    assert controller.status()["sequence_ready"]
    seed = transform(np.eye(3), [0.40, -0.04, 0.28])
    with pytest.raises(ValueError, match="seed pose"):
        controller.generate_poses()
    controller.record_seed(seed)
    message = controller.generate_poses()
    status = controller.status()
    assert "Generated 18 poses" in message
    assert status["planned_pose_count"] == 18
    assert status["sequence_state"] == "poses_ready"
    first = np.asarray(controller.poses[0]["matrix"])
    np.testing.assert_allclose(first, seed, atol=1e-9)
    translations = np.asarray([np.asarray(pose["matrix"])[:3, 3] for pose in controller.poses])
    assert np.linalg.norm(translations.max(axis=0) - translations.min(axis=0)) > 0.02
    controller.start()
    if sampling_mode == "semi-auto":
        assert controller.status()["sequence_state"] == "waiting_confirm"
        controller.confirm()
        assert controller.confirm_event.is_set()
    else:
        assert controller.status()["sequence_state"] == "moving"
        with pytest.raises(SequenceUnavailable, match="does not wait for per-pose confirm"):
            controller.confirm()
    controller.pause()
    assert controller.status()["sequence_state"] == "paused"
    controller.skip()
    assert controller.poses[0]["state"] == "skipped"


def test_manual_sampling_rejects_sequence_actions():
    from anyplug_ui.calibration_sequence import SequenceController

    controller = SequenceController("manual", "eye-in-hand")
    assert not controller.status()["sequence_ready"]
    with pytest.raises(ValueError, match="Manual sampling"):
        controller.record_seed()


def test_calibration_panel_switches_sequence_controls_for_both_mountings(monkeypatch):
    from PyQt5.QtCore import QObject, pyqtSignal
    from PyQt5.QtWidgets import QApplication
    from anyplug_ui.pages import Calibration

    monkeypatch.delenv("ANYPLUG_HANDEYE_LAUNCHER", raising=False)
    app = QApplication.instance() or QApplication([])

    class Backend(QObject):
        inventory_changed = pyqtSignal()
        changed = pyqtSignal()
        camera_sources = {"cam_0": {"RGB": ("/cam_0/color/image_rect_raw", "sensor_msgs/msg/Image")}}
        site_profiles = {"arm_main": {"model": "dobot_pulsa7"}, "cam_0": {"model": "realsense_d405"}}
        legacy = True

        def arm_model(self):
            return "dobot_pulsa7"

    page = Calibration(Backend())
    panel = page.handeye
    panel.sampling.setCurrentIndex(panel.sampling.findData("semi-auto"))
    assert not panel.sampling_panel.isHidden()
    assert panel.actions["detect"].isHidden()
    assert not panel.actions["record_seed"].isHidden()
    assert not panel.actions["confirm_pose"].isHidden()
    assert panel.confirm_each.isChecked()
    assert panel.translation_span.value() == 40
    panel.mode.setCurrentIndex(panel.mode.findData("eye-to-hand"))
    assert panel.translation_span.value() == 25
    assert panel.rotation_span.value() == 10
    panel.sampling.setCurrentIndex(panel.sampling.findData("auto"))
    assert panel.actions["confirm_pose"].isHidden()
    assert panel.confirm_each.isHidden()
    assert not panel.actions["start_sequence"].isHidden()
    panel.sampling.setCurrentIndex(panel.sampling.findData("manual"))
    assert panel.sampling_panel.isHidden()
    assert not panel.actions["detect"].isHidden()
    page.close()
    page.deleteLater()
    app.processEvents()


def _fake_session(sampling_mode="auto", mounting="eye-in-hand"):
    from types import SimpleNamespace
    from anyplug_ui.calibration_server import CalibrationSession, parse_args

    args = parse_args(["--arm-model", "dobot_pulsa7", "--sampling-mode", sampling_mode,
                       "--calibration-mode", mounting, "--confirm-each-step" if sampling_mode == "semi-auto"
                       else "--no-confirm-each-step"])
    moved = []

    def missing_camera():
        raise ValueError("no camera")

    ros = SimpleNamespace(
        arm_model="dobot_pulsa7", color_topic="/cam_0/color/image_rect_raw",
        info_topic="/cam_0/color/camera_info", rectified=False,
        camera=missing_camera, robot_status=lambda: (True, "fake robot"),
        robot=lambda after=None: SimpleNamespace(matrix=transform(np.eye(3), [0.4, 0.0, 0.3])),
        motion_status=lambda: (True, "fake motion"),
        prepare_motion=lambda: None, stop_motion=lambda: None,
        move_to=lambda matrix, speed, interrupted=None: moved.append((np.asarray(matrix), speed)),
    )
    session = CalibrationSession(ros, args)
    session.detect = lambda: "Grid detected · 0.12 px RMS"
    session.capture = lambda: f"Captured sample {len(session.samples) + 1}"
    return session, moved


def test_calibration_server_records_seed_and_generates_poses():
    pytest.importorskip("rclpy")
    session, _ = _fake_session("semi-auto", "eye-to-hand")
    status = session.status()
    assert status["sampling_mode"] == "semi-auto"
    assert status["calibration_mode"] == "eye-to-hand"
    assert status["sequence_ready"]
    assert status["confirm_each_step"]
    message = session._sequence_action("record_seed", {"sampling_mode": "semi-auto", "calibration_mode": "eye-to-hand"})
    assert "Seed pose recorded" in message
    generated = session._sequence_action("generate_poses")
    assert "Generated 18 poses" in generated
    assert session.status()["sequence_state"] == "poses_ready"


def test_auto_sequence_moves_and_captures_each_planned_pose():
    pytest.importorskip("rclpy")
    session, moved = _fake_session("auto", "eye-in-hand")
    session.record_seed()
    session.generate_poses()
    session.start_sequence()
    session.sequence_worker.join(timeout=8)
    status = session.status()
    assert status["sequence_state"] == "completed"
    assert status["captured_pose_count"] == 18
    assert len(moved) == 18
    assert moved[0][1] == 10


def test_semi_auto_sequence_waits_for_confirm_before_each_pose():
    pytest.importorskip("rclpy")
    from time import monotonic, sleep

    session, moved = _fake_session("semi-auto", "eye-in-hand")
    session.record_seed()
    session.generate_poses()
    session.start_sequence()
    deadline = monotonic() + 2
    while session.status()["sequence_state"] != "waiting_confirm" and monotonic() < deadline:
        sleep(0.02)
    assert session.status()["sequence_state"] == "waiting_confirm"
    assert moved == []
    for _ in range(18):
        deadline = monotonic() + 2
        while session.status()["sequence_state"] != "waiting_confirm" and monotonic() < deadline:
            if session.status()["sequence_state"] == "completed":
                break
            sleep(0.02)
        if session.status()["sequence_state"] == "completed":
            break
        index = session.status()["pose_index"]
        session.confirm_pose()
        deadline = monotonic() + 2
        while (session.status()["pose_index"] == index
               and session.status()["sequence_state"] != "completed"
               and monotonic() < deadline):
            sleep(0.02)
    session.sequence_worker.join(timeout=8)
    assert session.status()["sequence_state"] == "completed"
    assert len(moved) == 18

