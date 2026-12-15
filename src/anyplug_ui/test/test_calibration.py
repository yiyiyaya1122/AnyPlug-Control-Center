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
        camera_sources = {}
        legacy = True

        def arm_model(self):
            return "flexiv_rizon4"

    backend = Backend()
    page = Calibration(backend)
    page.refresh()
    panel = page.handeye
    assert panel.arm_model() == "flexiv_rizon4"
    panel.arm.setCurrentIndex(panel.arm.findData("dobot_pulsa7"))
    assert panel.arm_model() == "dobot_pulsa7"
    assert panel.start.isEnabled()
    assert panel.image.text() == "/cam0/color/image_rect_raw"
    assert (panel.cols.value(), panel.rows.value()) == (4, 5)
    page.close()
    page.deleteLater()
    app.processEvents()
