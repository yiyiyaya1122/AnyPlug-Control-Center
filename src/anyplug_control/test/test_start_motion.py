"""Offline checks for XML start ranges and signed Base Y references."""
from types import SimpleNamespace
import numpy as np
import pytest

from anyplug_control.control_laws import GroundPinInsertion, InsertionConfig, TargetObservation
from anyplug_control.dobot_adapter import StartPoseMove
from anyplug_interfaces.action import DpiStartMove


@pytest.mark.parametrize("motion", ["move_l", "move_j_pose"])
def test_pose_bounds(motion):
    move = StartPoseMove(SimpleNamespace())
    req = DpiStartMove.Goal(motion=motion, target=[525.5, 0., 0., 0., 0., 45.],
                            speed=10, acceleration=5, max_distance_mm=250., max_rotation_deg=50.)
    move.reset(0., req)
    with pytest.raises(ValueError, match="displacement"):
        move.check_range(np.eye(4))
    req.max_distance_mm = 530.
    req.max_rotation_deg = 30.
    move.reset(0., req)
    with pytest.raises(ValueError, match="displacement"):
        move.check_range(np.eye(4))
    req.max_rotation_deg = 50.
    move.reset(0., req)
    move.check_range(np.eye(4))


def test_joint_bounds_and_feedback():
    arm = SimpleNamespace(joints_deg=None)
    move = StartPoseMove(arm)
    req = DpiStartMove.Goal(motion="move_j_joint", target=[0., 0., 0., 0., 0., -31.],
                            speed=10, acceleration=5, max_joint_delta_deg=30.)
    move.reset(0., req)
    with pytest.raises(ValueError, match="q_actual"):
        move.check_range(np.eye(4))
    arm.joints_deg = np.zeros(6)
    with pytest.raises(ValueError, match="joint change"):
        move.check_range(np.eye(4))
    arm.joints_deg[5] = -1.
    move.check_range(np.eye(4))
    assert not move.reached(np.eye(4))
    arm.joints_deg[5] = -31.
    assert move.reached(np.eye(4))


@pytest.mark.parametrize("ref,offset,goal_mm", [
    ("flange", 0., 100.), ("flange", 5., 105.), ("tip", 0., 90.), ("initial", 0., 60.)])
def test_y_reference(ref, offset, goal_mm):
    tool = np.eye(4)
    tool[1, 3] = .06
    c = GroundPinInsertion(InsertionConfig(stop_at="follow"), tool, np.array([0., .01, 0.]),
                           y_reference=ref, y_offset_mm=offset)
    c.observe(TargetObservation(1., np.array([.05, .10, 0.]), np.array([0., .07, 0.])), 0.)
    c.start(1., tool)
    assert 100. + 1000. * c.follower.y_offset_m == pytest.approx(goal_mm)
