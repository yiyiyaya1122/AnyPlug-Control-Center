from math import pi
from types import SimpleNamespace
import numpy as np
from anyplug_ui.scene import RobotScene, load_model
from anyplug_ui.app import models_path


def test_p0_model_and_flange():
    parts = load_model(models_path(None), "aubo_is7")
    assert parts["wrist3_Link"].frame[1, 3] == -.116
    scene = SimpleNamespace(model="aubo_is7", parts=parts, positions={})
    frames = RobotScene._frames(scene)
    assert np.allclose(frames["base_link"], np.eye(4))
    assert np.allclose(RobotScene._flange_frame(scene, frames), frames["wrist3_Link"])
    assert np.isclose(np.linalg.det(frames["wrist3_Link"][:3, :3]), 1.)


def test_tcp_rpy_transform_and_stale_clear():
    updates = []
    scene = SimpleNamespace(live_tcp=None, request_frame=lambda: updates.append(True))
    RobotScene.set_tcp_pose(scene, [1., 2., 3., pi/2, 0., 0.])
    assert np.allclose(scene.live_tcp[:3, 3], [1., 2., 3.])
    assert np.allclose(scene.live_tcp[:3, :3], [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-12)
    RobotScene.set_tcp_pose(scene, [1., 2., 3., pi/2, 0., 0.])
    assert len(updates) == 1
    RobotScene.set_tcp_pose(scene, None)
    assert scene.live_tcp is None
    RobotScene.set_tcp_pose(scene, [float("nan")]*6)
    assert scene.live_tcp is None


def test_aubo_default_view_matches_pendant_directions():
    from PyQt5.QtCore import QPointF
    scene = SimpleNamespace(station=False, model="aubo_is7", update=lambda: None,
                            view_changed=SimpleNamespace(emit=lambda: None))
    RobotScene.reset(scene)
    scene.width = lambda: 500
    scene.height = lambda: 600
    project, _ = RobotScene._projector(scene)
    points = np.array([[0,0,0],[.17,0,0],[0,.17,0],[0,0,.17]])
    pixels, _ = project(points)
    vectors = pixels[1:] - pixels[0]
    assert vectors[0,0] < 0 and vectors[0,1] > 0
    assert vectors[1,0] > 0 and vectors[2,1] < 0




def test_view_step_basis_is_not_base_axis_swap():
    from scipy.spatial.transform import Rotation
    scene = SimpleNamespace(azimuth=90., live_tcp=np.eye(4))
    view = RobotScene.step_rotation(scene, "View")
    assert np.allclose(view[:,0], [0,1,0], atol=1e-12)
    assert np.allclose(view[:,1], [-1,0,0], atol=1e-12)
    assert np.allclose(view[:,2], [0,0,1])
    assert np.isclose(np.linalg.det(view), 1.)
    assert np.allclose(RobotScene.step_rotation(scene, "Base"), np.eye(3))
    scene.azimuth = 0.
    assert np.allclose(RobotScene.step_rotation(scene, "View"), np.eye(3))
