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
    from anyplug_interfaces.action import DpiStartMove as Move, ExecuteDpiStep as Step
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
            motion="move_l", max_distance_mm=250., max_rotation_deg=30.,
            target=[514.2943, -43.9915, 530.3332, -90.0049, 0.0005, -90.0004],
            speed=10, acceleration=5, user=0, tool=0,
        )
        assert node.accept(move_goal, prepare=True) == GoalResponse.REJECT
        start = Step.Goal(session_id="a"*32, stage=2, operation="StartDpiSession")
        assert node.accept(start) == GoalResponse.ACCEPT
        node.reserved = False
        node.session, node.stage = start.session_id, start.stage
        node.heartbeat = monotonic()
        node.handoff_until = node.heartbeat + 1
        node.completed = start.operation
        assert node.accept(move_goal, prepare=True) == GoalResponse.ACCEPT
        node.reserved = False
        step = Step.Goal(session_id=start.session_id, stage=2, operation="ShallowInsertion",
                         depth_mm=1.5, speed_mm_s=2.)
        assert node.accept(step) == GoalResponse.REJECT
        node.completed = "WaitSocketStationary"
        step.session_id = "b"*32
        assert node.accept(step) == GoalResponse.REJECT
        step.session_id = start.session_id
        for depth in (0., -1., 1.6, float("nan")):
            step.depth_mm = depth
            assert node.accept(step) == GoalResponse.REJECT
        step.depth_mm = 1.5
        assert node.accept(step) == GoalResponse.ACCEPT
        node.reserved = False
        node.insertion = object()
        node.handoff_until = monotonic() - 1
        assert node.accept(step) == GoalResponse.REJECT
        node.update()
        assert node.adapter.stops == 1
        node.update()
        assert not node.session and node.status.state == "FAILED"
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_base_x_plane_fallback_accuracy_and_guards(tmp_path):
    import cv2
    from anyplug_control.socket_follow_adapter import BaseXPlaneFallback, load_socket_vision_calibration

    # Build a synthetic socket_vision calibration file matching real D405 geometry
    T_fc = np.array([
        [0.99913803, -0.03985137, 0.01162181, -0.01248167],
        [0.02679419, 0.83295448, 0.55269241, -0.12405995],
        [-0.03170599, -0.55190461, 0.83330428, 0.06462394],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)
    # Orthonormalize R cleanly
    u_svd, _, vt_svd = np.linalg.svd(T_fc[:3, :3])
    T_fc[:3, :3] = u_svd @ vt_svd
    K = np.array([
        [392.735565, 0.0, 317.937683],
        [0.0, 391.759216, 250.052094],
        [0.0, 0.0, 1.0],
    ], dtype=float)
    D = np.array([-0.050913, 0.050760, -0.000636, 0.000461, -0.016782], dtype=float)
    run_id = "eye-in-hand-test-run"
    cal_file = tmp_path / f"{run_id}.json"
    cal_file.write_text(json.dumps({
        "recommended_method": "DANIILIDIS",
        "result_transform": "T_tcp_camera",
        "camera_source": {"rect": False},
        "methods": {"DANIILIDIS": {"T_tcp_camera": T_fc.tolist()}},
        "intrinsics": {"K": K.tolist(), "D": D.tolist()},
    }))

    loaded_T, loaded_K, loaded_D = load_socket_vision_calibration(run_id, "DANIILIDIS", search_dirs=(tmp_path,))
    assert np.allclose(loaded_T, T_fc, atol=1e-6)
    assert np.allclose(loaded_K, K, atol=1e-6)
    assert loaded_D is not None and np.allclose(loaded_D, D, atol=1e-6)

    # Flange orientation Rx=-90, Ry=0, Rz=-90 (same as live Dobot PULSA 7)
    R_bf = Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_matrix()

    def make_flange(x, y, z):
        T = np.eye(4, dtype=float)
        T[:3, :3] = R_bf
        T[:3, 3] = [x, y, z]
        return T

    def project_base_to_px(p_base, T_bf):
        T_bc = T_bf @ T_fc
        p_cam = T_bc[:3, :3].T @ (p_base - T_bc[:3, 3])
        uv = cv2.projectPoints(p_cam.reshape(1, 3), np.zeros(3), np.zeros(3), K, D)[0].reshape(2)
        return uv.tolist()

    buf = FeedbackBuffer(max_age_s=20.0)
    T_bf_0 = make_flange(0.514, -0.044, 0.530)
    T_bf_1 = make_flange(0.530, -0.040, 0.531)  # arm moved 16 mm closer in X and 4 mm in Y
    buf.push(100.0, T_bf_0, 7)
    buf.push(100.5, T_bf_1, 7)
    buf.push(105.0, T_bf_1, 7)
    buf.push(116.0, T_bf_1, 7)

    p_socket_0 = np.array([0.745, -0.041, 0.547], dtype=float)
    p_socket_1 = np.array([0.745, -0.036, 0.5475], dtype=float)  # moved 5 mm in Y on same Base-X plane

    def obs_json(stamp_s, *, xyz_valid, pixel_valid=True, ncc=0.92, reason="ok",
                 p_base=None, uv=None, matched=True, key="k1", run=run_id):
        payload = {
            "schema": "socket_follow.observation.v2",
            "stamp_ns_text": str(int(round(stamp_s * 1e9))),
            "xyz_valid": xyz_valid,
            "pose_valid": xyz_valid,
            "pixel_valid": pixel_valid,
            "control_valid": False,
            "reason": reason,
            "ncc": ncc,
            "handeye": {"key": key, "run": run, "method": "DANIILIDIS", "matched": matched},
        }
        if uv is not None:
            payload["center_px"] = uv
            payload["holes_px"] = {"P1": uv, "P2": uv, "P3": uv}
        if xyz_valid and p_base is not None:
            payload["center_m"] = p_base.tolist()
            payload["holes_m"] = {"P1": p_base.tolist(), "P2": p_base.tolist(), "P3": p_base.tolist()}
            T_bs = np.eye(4, dtype=float)
            T_bs[:3, 3] = p_base
            payload["T_base_socket"] = T_bs.tolist()
        return json.dumps(payload)

    fb = BaseXPlaneFallback(search_dirs=(tmp_path,))

    # 1) Valid frame latches plane_x_m and passes self-verification (< 0.5 mm)
    uv0 = project_base_to_px(p_socket_0, T_bf_0)
    _, s0, used0 = fb.parse_with_fallback(
        obs_json(100.0, xyz_valid=True, p_base=p_socket_0, uv=uv0),
        feedback_buffer=buf, allow_fallback=True,
    )
    assert not used0
    assert fb.verified and fb.last_residual_m < 1e-4
    assert s0.source == "pair_checked"

    # 2) Depth-invalid frame 450 ms later with strong RGB tracking succeeds with < 0.1 mm error
    uv1 = project_base_to_px(p_socket_1, T_bf_1)
    _, s1, used1 = fb.parse_with_fallback(
        obs_json(100.5, xyz_valid=False, reason="本帧深度无效", ncc=0.90, uv=uv1),
        feedback_buffer=buf, allow_fallback=True,
    )
    assert used1
    assert s1.source == "rgb_plane_fallback"
    assert np.linalg.norm(s1.target_base - p_socket_1) < 1e-4

    # 3) Guard checks: low NCC, wrong reason, handeye mismatch, timeout > 1.0 s, allow_fallback=False
    with pytest.raises(ValueError):
        fb.parse_with_fallback(
            obs_json(100.5, xyz_valid=False, reason="本帧深度无效", ncc=0.55, uv=uv1),
            feedback_buffer=buf, allow_fallback=True,
        )
    with pytest.raises(ValueError):
        fb.parse_with_fallback(
            obs_json(100.5, xyz_valid=False, reason="等待唯一 Tool0 反馈源", ncc=0.95, uv=uv1),
            feedback_buffer=buf, allow_fallback=True,
        )
    with pytest.raises(ValueError):
        fb.parse_with_fallback(
            obs_json(100.5, xyz_valid=False, reason="本帧深度无效", ncc=0.95, uv=uv1, matched=False),
            feedback_buffer=buf, allow_fallback=True,
        )
    # 5.0 s near-field continuous fallback is allowed (within 15 s limit)
    _, s_near, used_near = fb.parse_with_fallback(
        obs_json(105.0, xyz_valid=False, reason="本帧深度无效", ncc=0.71, uv=uv1),
        feedback_buffer=buf, allow_fallback=True,
    )
    assert used_near and s_near.source == "rgb_plane_fallback"
    # Exceeding 15.0 s limit is still rejected
    with pytest.raises(ValueError):
        fb.parse_with_fallback(
            obs_json(116.0, xyz_valid=False, reason="本帧深度无效", ncc=0.95, uv=uv1),
            feedback_buffer=buf, allow_fallback=True,
        )
    with pytest.raises(ValueError):
        fb.parse_with_fallback(
            obs_json(100.5, xyz_valid=False, reason="本帧深度无效", ncc=0.95, uv=uv1),
            feedback_buffer=buf, allow_fallback=False,
        )

    # 4) Hand-eye mismatch guard: if true holes_m is shifted by 20 mm from calibration, verified=False
    fb_bad = BaseXPlaneFallback(search_dirs=(tmp_path,))
    fb_bad.parse_with_fallback(
        obs_json(100.0, xyz_valid=True, p_base=p_socket_0 + np.array([0.0, 0.0, -0.020]), uv=uv0),
        feedback_buffer=buf, allow_fallback=True,
    )
    assert not fb_bad.verified
    with pytest.raises(ValueError):
        fb_bad.parse_with_fallback(
            obs_json(100.5, xyz_valid=False, reason="本帧深度无效", ncc=0.95, uv=uv1),
            feedback_buffer=buf, allow_fallback=True,
        )


def test_ibvs_controller_closed_loop_convergence_and_guards():
    from anyplug_control.ibvs_controller import IbvsConfig, IbvsController, IbvsFeatureSample

    # Real 18:41 tilted T_flange_camera (33.5 deg pitch) and D405 K
    T_fc = np.array([
        [0.99913803, -0.03985137, 0.01162181, -0.01248167],
        [0.02679419, 0.83295448, 0.55269241, -0.12405995],
        [-0.03170599, -0.55190461, 0.83330428, 0.06462394],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)
    u_svd, _, vt_svd = np.linalg.svd(T_fc[:3, :3])
    T_fc[:3, :3] = u_svd @ vt_svd
    fx, fy, cx, cy = 392.7356, 391.7592, 317.9377, 250.0521

    R_bf = Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_matrix()
    T_true = np.eye(4, dtype=float)
    T_true[:3, :3] = R_bf
    T_true[:3, 3] = [0.544, -0.041, 0.530]
    p_hole = np.array([0.745, -0.038, 0.547], dtype=float)

    def project(T_bf):
        T_bc = T_bf @ T_fc
        p_cam = T_bc[:3, :3].T @ (p_hole - T_bc[:3, 3])
        return np.array([fx * p_cam[0] / p_cam[2] + cx, fy * p_cam[1] / p_cam[2] + cy]), float(p_cam[2])

    target_px, true_z = project(T_true)

    # Start with PBVS residual bias: +3.0 mm in Base-Y, -2.5 mm in Base-Z
    T_start = T_true.copy()
    T_start[1, 3] += 0.0030
    T_start[2, 3] -= 0.0025

    cfg = IbvsConfig(gain_lambda=2.0, pixel_tolerance_px=0.5, hold_s=0.25)
    ctrl = IbvsController(cfg, T_start, T_fc, started_s=10.0)

    tool = T_start.copy()
    t = 10.0
    dt = 0.04
    aligned = False
    for _ in range(100):
        t += dt
        cur_px, _ = project(tool)
        obs = IbvsFeatureSample(
            stamp_s=t - 0.02, mode="reference_pixel", valid=True,
            current_px=cur_px, target_px=target_px, error_px=cur_px - target_px,
            angle_error_deg=0.0, approx_depth_m=true_z * 1.12,  # 12% Z error to verify robustness
            fx=fx, fy=fy, cx=cx, cy=cy, confidence=0.92,
        )
        out = ctrl.step(t, dt, tool, obs)
        tool = out["command"]
        if out["aligned"]:
            aligned = True
            break

    assert aligned
    assert np.isclose(tool[0, 3], T_start[0, 3], atol=1e-9)  # zero Base-X drift
    assert np.linalg.norm(tool[1:3, 3] - T_true[1:3, 3]) < 0.00025  # < 0.25 mm final error!

    # Guard: stale feature rejected
    stale_obs = IbvsFeatureSample(
        stamp_s=t - 0.50, mode="reference_pixel", valid=True,
        current_px=target_px, target_px=target_px, error_px=np.zeros(2),
        angle_error_deg=0.0, approx_depth_m=0.19, fx=fx, fy=fy, cx=cx, cy=cy, confidence=0.95,
    )
    with pytest.raises(ValueError, match="IBVS_STALE_FEATURE"):
        ctrl.step(t, dt, tool, stale_obs)

    # Guard: low confidence rejected
    low_conf = IbvsFeatureSample(
        stamp_s=t - 0.02, mode="reference_pixel", valid=True,
        current_px=target_px, target_px=target_px, error_px=np.zeros(2),
        angle_error_deg=0.0, approx_depth_m=0.19, fx=fx, fy=fy, cx=cx, cy=cy, confidence=0.40,
    )
    with pytest.raises(ValueError, match="IBVS_INVALID_FEATURE"):
        ctrl.step(t, dt, tool, low_conf)


def test_s3_full_insertion_interlock_and_bounds():
    from anyplug_control.live_session import valid_parameters
    from types import SimpleNamespace

    def make_req(op, **kw):
        base = dict(operation=op, y_reference="", y_offset_mm=0.0, duration_s=0.0,
                    speed_mm_s=0.0, gap_mm=0.0, depth_mm=0.0, tolerance_mm=0.0)
        base.update(kw)
        return SimpleNamespace(**base)

    assert valid_parameters(make_req("FullInsertion", depth_mm=22.0, speed_mm_s=4.0, duration_s=0.5))
    assert not valid_parameters(make_req("FullInsertion", depth_mm=1.0, speed_mm_s=4.0, duration_s=0.5))
    assert not valid_parameters(make_req("FullInsertion", depth_mm=35.0, speed_mm_s=4.0, duration_s=0.5))
    assert not valid_parameters(make_req("FullInsertion", depth_mm=22.0, speed_mm_s=12.0, duration_s=0.5))
