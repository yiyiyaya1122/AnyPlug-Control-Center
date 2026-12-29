"""Unit & ROS contract tests for anyplug_control (calibration/TCP, pluggable perception, S1/S2)."""
from types import SimpleNamespace
import json
from time import monotonic
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from anyplug_control.calibration_store import (
    StationCalibration,
    load_tcp_profile,
    resolve_station_calibration,
    resolve_target_to_base,
    save_tcp_profile,
    save_tcp_to_handeye,
    solve_tcp_pivot,
)
from anyplug_control.control_laws import (
    AxisVelocityEstimator,
    GroundPinInsertion,
    InsertionConfig,
    StationaryGate,
    TargetObservation,
)
from anyplug_control.dobot_adapter import FeedbackBuffer, build_movl_request, parse_move_request


def _make_handeye_file(tmp_path, include_tcp=False):
    T_fc = np.eye(4)
    T_fc[:3, :3] = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
    T_fc[:3, 3] = [-0.08, 0.01, 0.04]
    data = {
        "robot_reference_mode": "flange",
        "robot_tool_reference": "dobot_tool0",
        "calibration_mode": "eye-in-hand",
        "camera_optical_frame": "cam_0_color_optical_frame",
        "result_transform": "T_tcp_camera",
        "recommended_method": "DANIILIDIS",
        "acceptance": {"passed": True, "failure": ""},
        "methods": {"DANIILIDIS": {"T_tcp_camera": T_fc.tolist()}},
    }
    if include_tcp:
        data["tcp_to_flange_mount"] = {
            "parent_frame": "flange",
            "child_frame": "tcp",
            "translation_mm_xyz": [-0.61, -16.34, 150.53],
        }
    p = tmp_path / "handeye_result.json"
    p.write_text(json.dumps(data))
    return p, T_fc


def test_tcp_pivot_solver_and_storage(tmp_path):
    true_tcp = np.array([-0.00061, -0.01634, 0.15053])
    pivot_world = np.array([0.52, -0.04, 0.31])
    poses = []
    for angles in ([0, 0, 0], [20, 0, 0], [0, 25, 0], [0, 0, 30], [-15, 20, -10], [18, -15, 22]):
        R = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = pivot_world - R @ true_tcp
        poses.append(T)
    sol = solve_tcp_pivot(poses)
    assert np.allclose(sol["tip_in_tool_m"], true_tcp, atol=1e-6)
    assert sol["rms_m"] < 1e-6

    he_path, _ = _make_handeye_file(tmp_path, include_tcp=False)
    prof = save_tcp_profile("gb10a", sol["tip_in_tool_mm"], handeye_path=he_path, rms_mm=sol["rms_m"]*1000., root=tmp_path)
    loaded = load_tcp_profile(prof)
    assert np.allclose(loaded, true_tcp, atol=1e-6)

    cal_from_prof = resolve_station_calibration(he_path, tcp_profile=prof)
    assert np.allclose(cal_from_prof.tip_in_tool_m, true_tcp, atol=1e-6)

    save_tcp_to_handeye(he_path, sol["tip_in_tool_mm"], rms_mm=sol["rms_m"]*1000.)
    cal_from_he = resolve_station_calibration(he_path)
    assert np.allclose(cal_from_he.tip_in_tool_m, true_tcp, atol=1e-6)


def test_resolve_target_camera_and_external_base_frames(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from anyplug_interfaces.msg import SocketTargetObservation

    he_path, T_fc = _make_handeye_file(tmp_path, include_tcp=True)
    cal = resolve_station_calibration(he_path)

    buf = FeedbackBuffer()
    T0 = np.eye(4)
    T0[:3, 3] = [0.40, 0.00, 0.50]
    T1 = np.eye(4)
    T1[:3, 3] = [0.40, 0.10, 0.50]
    buf.push(10.0, T0, 5)
    buf.push(10.1, T1, 5)

    # 1) Camera-frame observation at midpoint t=10.05 -> interpolated flange y=0.05
    p_cam = np.array([0.02, -0.03, 0.25])
    obs_cam = SocketTargetObservation()
    obs_cam.header.stamp.sec = 10
    obs_cam.header.stamp.nanosec = 50_000_000
    obs_cam.header.frame_id = "cam_0_color_optical_frame"
    obs_cam.source = "pair_checked"
    obs_cam.valid = True
    obs_cam.pose.position.x, obs_cam.pose.position.y, obs_cam.pose.position.z = p_cam.tolist()
    obs_cam.pose.orientation.w = 1.0
    obs_cam.plane_rms_m = 0.001
    obs_cam.consistency_error_m = 0.0004
    sample = resolve_target_to_base(obs_cam, buf, cal)
    T_mid = np.eye(4)
    T_mid[:3, 3] = [0.40, 0.05, 0.50]
    expected_base = (T_mid @ T_fc @ np.r_[p_cam, 1.0])[:3]
    assert np.allclose(sample.target_base, expected_base, atol=1e-6)
    assert sample.source == "pair_checked"

    # Wrong camera optical frame is rejected
    obs_cam.header.frame_id = "cam_1_color_optical_frame"
    with pytest.raises(ValueError):
        resolve_target_to_base(obs_cam, buf, cal)

    # 2) External interface publishing directly in base_link
    obs_base = SocketTargetObservation()
    obs_base.header.stamp.sec = 10
    obs_base.header.stamp.nanosec = 50_000_000
    obs_base.header.frame_id = "base_link"
    obs_base.source = "external_pose"
    obs_base.valid = True
    obs_base.pose.position.x, obs_base.pose.position.y, obs_base.pose.position.z = 0.58, -0.02, 0.48
    obs_base.pose.orientation.w = 1.0
    obs_base.has_velocity = True
    obs_base.velocity_m_s = [0.0, 0.005, 0.0]
    obs_base.plane_rms_m = float("nan")
    obs_base.consistency_error_m = float("nan")
    sample_ext = resolve_target_to_base(obs_base, buf, cal)
    assert np.allclose(sample_ext.target_base, [0.58, -0.02, 0.48], atol=1e-6)
    assert sample_ext.has_velocity and np.isclose(sample_ext.velocity_base[1], 0.005)


def test_decoupled_dpi_control_node_s1_s2_and_sim(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.action import GoalResponse
    from anyplug_interfaces.action import DpiMoveL as Move, ExecuteDpiStage as Stage
    from anyplug_control.dpi_control_node import DpiControlNode, SimulationModel

    # Pure simulation model S1->S2->S3 handoff
    sim = SimulationModel()
    for stage in (1, 2, 3):
        for _ in range(1200):
            data = sim.step()
            if sim.ready:
                break
        assert sim.ready and not data["physical_success_verified"]
        if stage < 3:
            sim.advance(stage + 1)

    # Live S2 node contract with mock adapter
    he_path, _ = _make_handeye_file(tmp_path, include_tcp=True)
    cal = resolve_station_calibration(he_path)

    class FakeAdapter:
        def __init__(self):
            self.buffer = FeedbackBuffer()
            self.stops = 0
            self.confirmed = True
            self.ever_commanded = False
            self.stop_future = None
            self.conflicting = False
        def now_s(self):
            return monotonic()
        def stop(self):
            self.stops += 1
        def stopped(self):
            return self.confirmed

    rclpy.init()
    try:
        node = DpiControlNode(simulation=False, supports_s2=True, calibration=cal, adapter=FakeAdapter())
        move_goal = Move.Goal(
            session_id="a"*32, stage=2,
            target_pose=[514.2943, -43.9915, 530.3332, -90.0049, 0.0005, -90.0004],
            speed=10, acceleration=5, user=0, tool=0,
        )
        assert node.accept(move_goal, prepare=True) == GoalResponse.ACCEPT
        node.reserved = False
        node.prepared = ("a"*32, 2, monotonic())
        stage_goal = Stage.Goal(session_id="a"*32, stage=2, final_stage=True, standalone=True, simulation=False)
        assert node.accept(stage_goal, prepare=False) == GoalResponse.ACCEPT
        node.destroy_node()
    finally:
        rclpy.shutdown()
