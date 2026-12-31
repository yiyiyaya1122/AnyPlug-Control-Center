"""Unit and ROS2 integration tests for AUBO admittance ForceHybrid service."""
from threading import Event, Thread
from time import monotonic, sleep
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Pose
from std_srvs.srv import Trigger

from anyplug_interfaces.srv import AuboForceHybrid
from aubo_driver import force_hybrid as fh
from aubo_driver import node as driver

IP = "192.0.2.10"


def make_pose(x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (
        float(qx), float(qy), float(qz), float(qw)
    )
    return p


def until(pred, timeout=5.0):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if pred():
            return
        sleep(0.02)
    pytest.fail("ROS2 operation timed out")


def test_quat_to_rpy_matches_aubo_sdk_vector():
    # Vector from AUBO SDK math.h: rpy=[0.611, 0.785, 0.960] <-> quat(w,x,y,z)=[0.834722, 0.0780426, 0.451893, 0.304864]
    rx, ry, rz = fh.quat_to_rpy(0.0780426, 0.451893, 0.304864, 0.834722)
    assert rx == pytest.approx(0.611, abs=1e-4)
    assert ry == pytest.approx(0.785, abs=1e-4)
    assert rz == pytest.approx(0.960, abs=1e-4)
    with pytest.raises(ValueError, match="zero"):
        fh.quat_to_rpy(0.0, 0.0, 0.0, 0.0)


def test_base_wrench_to_tcp_removes_base_origin_lever_arm():
    # Measured from real AUBO iS7: pure vertical force at r=[0.459,-0.079,0.346] produces r x F at Base origin
    from aubo_driver.telemetry import base_wrench_to_tcp
    pose = [0.459146, -0.078736, 0.345887, -2.98926, 0.02629, -3.10880]
    base_w = [0.751, 2.871, 13.794, -2.081, -6.046, 1.367]
    tcp_w = base_wrench_to_tcp(pose, base_w)
    # Torque at TCP point must be near zero (< 0.05 N*m), not -6.05 N*m!
    assert abs(tcp_w[3]) < 0.05
    assert abs(tcp_w[4]) < 0.05
    assert abs(tcp_w[5]) < 0.05
    # Since TCP +Z points nearly straight down (Base -Z), Fz_base=+13.8 -> Fz_tcp≈-14.0
    assert tcp_w[2] == pytest.approx(-14.05, abs=0.2)


def test_parse_zone_radius_and_force_coord():
    assert fh.parse_zone_radius("") == 0.0
    assert fh.parse_zone_radius("Z0") == 0.0
    assert fh.parse_zone_radius("Z50") == pytest.approx(0.05)
    assert fh.parse_zone_radius("0.015") == pytest.approx(0.015)
    with pytest.raises(ValueError):
        fh.parse_zone_radius("bad")

    tcp_off = [0.0, 0.0, 0.12, 0.0, 0.0, 0.0]
    cur_tcp = [0.4, -0.1, 0.3, 3.14, 0.0, 0.0]
    assert fh.resolve_force_coord("0 0 0 0 0 0 TCP ONLINE", tcp_off, cur_tcp) == (tcp_off, "TOOL_FORCE")
    assert fh.resolve_force_coord("", tcp_off, cur_tcp) == (tcp_off, "TOOL_FORCE")
    assert fh.resolve_force_coord("FLANGE", tcp_off, cur_tcp) == ([0.0] * 6, "TOOL_FORCE")
    assert fh.resolve_force_coord("BASE", tcp_off, cur_tcp) == ([0.0] * 6, "NONE")
    assert fh.resolve_force_coord("0 0 0 0 0 0 WORLD WORLD_ORIGIN", tcp_off, cur_tcp) == ([0.0] * 6, "NONE")
    assert fh.resolve_force_coord("TCP START", tcp_off, cur_tcp) == (cur_tcp, "FRAME_FORCE")
    assert fh.resolve_force_coord("0.1 0.2 0.3 0 0 1.57 FRAME", tcp_off, cur_tcp) == (
        [0.1, 0.2, 0.3, 0.0, 0.0, 1.57], "FRAME_FORCE"
    )


def test_compute_admittance_plug2_profile_and_per_waypoint_axis():
    # Mirrors plug2.xml Arm2ForceHybrid "垂直下压":
    # force_axis=[0,0,1,0,0,0], stiffness_scale=[0.7,0.7,1,0.7,0.7,1], wrench=[0,0,-25,0,0,0]
    comp, eff_w, m, d, k = fh.compute_admittance(
        force_axis=[0, 0, 1, 0, 0, 0],
        wrench=[0.0, 0.0, -25.0, 0.0, 0.0, 0.0],
        stiffness_scale=[0.7, 0.7, 1.0, 0.7, 0.7, 1.0],
        damping_scale=[0.0] * 6,
    )
    # X, Y, Rx, Ry compliant springs; Z active force (K=0); Rz rigid (compliance=False)
    assert comp == [True, True, True, True, True, False]
    assert eff_w == [0.0, 0.0, -25.0, 0.0, 0.0, 0.0]
    assert k[0] == pytest.approx(1400.0)
    assert k[1] == pytest.approx(1400.0)
    assert k[2] == 0.0
    assert k[3] == pytest.approx(70.0)
    assert k[4] == pytest.approx(70.0)
    assert all(v > 0.0 for v in m) and all(v > 0.0 for v in d)

    # Dynamic per-waypoint axis force: waypoint adds X=12N even when force_axis[0]==0
    comp2, eff_w2, _, _, k2 = fh.compute_admittance(
        force_axis=[0, 0, 1, 0, 0, 0],
        wrench=[12.0, 0.0, -30.0, 0.0, 0.0, 0.0],
        stiffness_scale=[0.7, 0.7, 1.0, 0.7, 0.7, 1.0],
        damping_scale=[0.5] * 6,
    )
    assert comp2[0] is True and eff_w2[0] == 12.0 and k2[0] == 0.0
    assert comp2[2] is True and eff_w2[2] == -30.0 and k2[2] == 0.0

    # Floating axis mode=2
    comp3, eff_w3, _, _, k3 = fh.compute_admittance(
        force_axis=[2, 2, 1, 0, 0, 0],
        wrench=[5.0, 5.0, -20.0, 0.0, 0.0, 0.0],
        stiffness_scale=[1.0] * 6,
        damping_scale=[0.5] * 6,
    )
    assert comp3 == [True, True, True, False, False, False]
    assert eff_w3 == [0.0, 0.0, -20.0, 0.0, 0.0, 0.0]
    assert k3[0] == 0.0 and k3[1] == 0.0 and k3[2] == 0.0

    # Explicit M/D/K override
    _, _, m4, d4, k4 = fh.compute_admittance(
        force_axis=[0, 0, 1, 0, 0, 0],
        wrench=[0.0, 0.0, -10.0, 0.0, 0.0, 0.0],
        stiffness_scale=[1.0] * 6,
        damping_scale=[0.5] * 6,
        admittance_m=[15.0, 15.0, 15.0, 1.5, 1.5, 1.5],
        admittance_d=[300.0, 300.0, 400.0, 20.0, 20.0, 20.0],
        admittance_k=[500.0, 500.0, 0.0, 30.0, 30.0, 30.0],
    )
    assert m4 == [15.0, 15.0, 15.0, 1.5, 1.5, 1.5]
    assert d4 == [300.0, 300.0, 400.0, 20.0, 20.0, 20.0]
    assert k4 == [500.0, 500.0, 0.0, 30.0, 30.0, 30.0]


class FakeAuboRpc:
    """In-memory mock of AUBO ARCS HTTP JSON-RPC endpoint for ForceControl testing."""

    def __init__(self, polls_per_move=2, stall_motion=False, tcp_force=None):
        self.calls = []
        self.polls_per_move = polls_per_move
        self.stall_motion = stall_motion
        self.fc_enabled = False
        self.remaining_polls = 0
        self.tcp_pose = [0.4, 0.0, 0.3, 0.0, 0.0, 0.0]
        self.tcp_force = list(tcp_force or [0.0, 0.0, -5.0, 0.0, 0.0, 0.0])
        self.raw_sensor = [1.0, -2.0, 3.0, 0.1, -0.1, 0.2]
        self.sensor_limits = [50.0, 50.0, 50.0, 10.0, 10.0, 10.0]
        self.tcp_offset = [0.0, 0.0, 0.1, 0.0, 0.0, 0.0]

    def handle_one(self, method, params):
        self.calls.append((method, params))
        if method == "rob1.RobotConfig.getRobotType":
            return "aubo_iS7"
        if method == "rob1.RobotConfig.getRobotSubType":
            return "P0"
        if method == "rob1.RobotConfig.hasTcpForceSensor":
            return True
        if method == "rob1.RobotConfig.getTcpOffset":
            return list(self.tcp_offset)
        if method == "rob1.RobotConfig.getLimitTcpMaxSpeed":
            return 2.0
        if method == "rob1.RobotConfig.setTcpForceOffset":
            self.last_force_offset = list(params[0])
            return 0
        if method == "rob1.RobotAlgorithm.calibrateTcpForceSensor":
            raw_list = params[0]
            # Simulate subtracting 10N gravity along Z from raw sensor
            raw = raw_list[0]
            return [[raw[0], raw[1], raw[2] - 10.0, raw[3], raw[4], raw[5]], [0.0, 0.0, 0.0], 0.0, [0.0] * 6]
        if method == "rob1.RobotManage.getOperationalMode":
            return "Manual"
        if method == "rob1.RobotManage.isHandguideEnabled":
            return False
        if method == "rob1.RobotManage.isSimulationEnabled":
            return False
        if method == "rob1.RobotState.getRobotModeType":
            return "Running"
        if method == "rob1.RobotState.getSafetyModeType":
            return "Normal"
        if method == "rob1.RobotState.getTcpPose":
            return list(self.tcp_pose)
        if method == "rob1.RobotState.getTcpForce":
            return list(self.tcp_force)
        if method == "rob1.RobotState.getTcpForceSensors":
            return list(self.raw_sensor)
        if method == "rob1.RobotState.isSteady":
            return self.remaining_polls == 0
        if method == "rob1.RobotState.isWithinSafetyLimits":
            return True
        if method == "rob1.MotionControl.getSpeedFraction":
            return 1.0
        if method == "rob1.MotionControl.getQueueSize":
            return 1 if self.remaining_polls > 0 else 0
        if method == "rob1.MotionControl.getExecId":
            if self.remaining_polls > 0:
                if not self.stall_motion:
                    self.remaining_polls -= 1
                return 42
            return -1
        if method == "rob1.MotionControl.moveLine":
            self.tcp_pose = list(params[0])
            self.remaining_polls = self.polls_per_move
            return 0
        if method == "rob1.MotionControl.stopJoint":
            self.remaining_polls = 0
            return 0
        if method == "rob1.ForceControl.isFcEnabled":
            return self.fc_enabled
        if method == "rob1.ForceControl.getFcSensorLimits":
            return list(self.sensor_limits)
        if method == "rob1.ForceControl.fcSetSensorLimits":
            self.sensor_limits = list(params[0])
            return 0
        if method == "rob1.ForceControl.setDynamicModel":
            return 0
        if method == "rob1.ForceControl.setTargetForce":
            return 0
        if method == "rob1.ForceControl.fcEnable":
            self.fc_enabled = True
            return 0
        if method == "rob1.ForceControl.fcDisable":
            self.fc_enabled = False
            return 0
        if method == "RuntimeMachine.getStatus":
            return "Stopped"
        raise AssertionError(f"Unexpected RPC method: {method}")

    def post(self, address, body):
        if isinstance(body, list):
            return [{"jsonrpc": "2.0", "id": item["id"], "result": self.handle_one(item["method"], item["params"])}
                    for item in body]
        return {"jsonrpc": "2.0", "id": body["id"], "result": self.handle_one(body["method"], body["params"])}


def _plug2_request():
    req = AuboForceHybrid.Request()
    req.waypoints = [make_pose(0.4, 0.0, 0.275), make_pose(0.4, 0.0, 0.265)]
    req.target_pose = make_pose(0.4, 0.0, 0.255)
    req.waypoint_wrenches = [0.0, 0.0, -25.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, -30.0, 0.0, 0.0, 0.0]
    req.target_wrench = [0.0, 0.0, -35.0, 0.0, 0.0, 0.0]
    req.linear_vel = 0.5
    req.linear_acc = 0.5
    req.zone_radius = "Z50"
    req.force_coord = "0 0 0 0 0 0 TCP ONLINE"
    req.force_axis = [0, 0, 1, 0, 0, 0]
    req.stiffness_scale = [0.7, 0.7, 1.0, 0.7, 0.7, 1.0]
    req.max_vel_force_dir = [0.7, 0.7, 0.7]
    req.timeout_ms = 5000
    return req


def test_force_hybrid_multi_waypoint_varying_wrenches(monkeypatch):
    rpc = FakeAuboRpc(polls_per_move=2)
    monkeypatch.setattr(fh.engine, "_post", rpc.post)

    spec = fh.from_ros_request(IP, _plug2_request())
    outcome = fh.ForceHybridCommand(spec).run()

    assert outcome.success is True
    assert outcome.stop_reason == "reached_target"
    assert outcome.completed_segments == 3
    assert rpc.fc_enabled is False

    target_force_calls = [p for m, p in rpc.calls if m == "rob1.ForceControl.setTargetForce"]
    assert len(target_force_calls) == 3
    assert [p[2][2] for p in target_force_calls] == [-25.0, -30.0, -35.0]
    assert all(p[4] == "TOOL_FORCE" for p in target_force_calls)
    assert all(p[0] == rpc.tcp_offset for p in target_force_calls)

    # fcEnable is entered ONCE for all 3 segments and disabled at the end
    assert sum(1 for m, _ in rpc.calls if m == "rob1.ForceControl.fcEnable") == 1
    assert sum(1 for m, _ in rpc.calls if m == "rob1.ForceControl.fcDisable") >= 1
    assert sum(1 for m, _ in rpc.calls if m == "rob1.MotionControl.moveLine") == 3


def test_force_hybrid_time_cap_returns_success(monkeypatch):
    rpc = FakeAuboRpc(polls_per_move=10, stall_motion=True)
    monkeypatch.setattr(fh.engine, "_post", rpc.post)

    req = _plug2_request()
    req.timeout_ms = 120
    spec = fh.from_ros_request(IP, req)
    outcome = fh.ForceHybridCommand(spec).run()

    assert outcome.success is True
    assert outcome.stop_reason == "timeout_cap"
    assert rpc.fc_enabled is False


def test_force_hybrid_max_wrench_triggers_and_restores_limits(monkeypatch):
    rpc = FakeAuboRpc(polls_per_move=5, stall_motion=True, tcp_force=[0.0, 0.0, -45.0, 0.0, 0.0, 0.0])
    monkeypatch.setattr(fh.engine, "_post", rpc.post)

    req = _plug2_request()
    req.enable_max_wrench = [0, 0, 1, 0, 0, 0]
    req.max_contact_wrench = [80.0, 80.0, 40.0, 15.0, 15.0, 15.0]
    spec = fh.from_ros_request(IP, req)
    outcome = fh.ForceHybridCommand(spec).run()

    assert outcome.success is False
    assert outcome.stop_reason == "max_wrench"
    assert rpc.fc_enabled is False
    # Original controller sensor limits restored
    assert rpc.sensor_limits == [50.0, 50.0, 50.0, 10.0, 10.0, 10.0]


def test_force_hybrid_uniform_wrench_blended_queue(monkeypatch):
    rpc = FakeAuboRpc(polls_per_move=2)
    monkeypatch.setattr(fh.engine, "_post", rpc.post)

    req = _plug2_request()
    req.waypoint_wrenches = []  # All segments reuse target_wrench
    req.zone_radius = "Z50"
    spec = fh.from_ros_request(IP, req)
    outcome = fh.ForceHybridCommand(spec).run()

    assert outcome.success is True
    assert outcome.completed_segments == 3
    move_calls = [p for m, p in rpc.calls if m == "rob1.MotionControl.moveLine"]
    assert len(move_calls) == 3
    # Intermediate waypoints get clamped blend radius > 0, final target gets 0.0
    assert move_calls[0][3] > 0.0
    assert move_calls[1][3] > 0.0
    assert move_calls[2][3] == 0.0


def test_ros2_force_hybrid_zero_sensor_and_stop(monkeypatch):
    rpc = FakeAuboRpc(polls_per_move=2)
    monkeypatch.setattr(fh.engine, "_post", rpc.post)
    sample_data = dict(
        address=IP, robots=["rob1"], model="aubo_iS7", variant="P0", simulation=False,
        mode="Running", safety="Normal", operational_mode="Manual", handguide=False,
        speed_fraction=1.0, position=[0.0] * 6, velocity=[0.0] * 6, tcp=[0.4, 0.0, 0.3, 0.0, 0.0, 0.0],
    )
    monkeypatch.setattr(driver.telemetry, "sample", lambda ip: dict(sample_data))

    rclpy.init(args=[])
    node = driver.AuboDriver(address=IP, controls=True)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    spin_thread = Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # 1. Zero force sensor service
        z_cli = node.create_client(Trigger, "/anyplug/aubo/zero_force_sensor")
        assert z_cli.wait_for_service(timeout_sec=2.0)
        z_fut = z_cli.call_async(Trigger.Request())
        until(z_fut.done)
        assert z_fut.result().success is True
        assert "zeroed" in z_fut.result().message.lower()
        # Verify 1-point payload-compensated offset was written (raw_z=3.0 -> offset_z=-7.0)
        assert rpc.last_force_offset[2] == pytest.approx(-7.0)

        # 2. Normal ForceHybrid service call
        fh_cli = node.create_client(AuboForceHybrid, "/anyplug/aubo/force_hybrid")
        assert fh_cli.wait_for_service(timeout_sec=2.0)
        fh_fut = fh_cli.call_async(_plug2_request())
        until(fh_fut.done)
        res = fh_fut.result()
        assert res.success is True
        assert res.stop_reason == "reached_target"
        assert res.completed_segments == 3

        # 3. Stop service cancels active ForceHybrid cleanly
        rpc.stall_motion = True
        fh_fut2 = fh_cli.call_async(_plug2_request())
        until(lambda: node.active is not None and node.active.sent.is_set())
        stop_cli = node.create_client(Trigger, "/anyplug/aubo/stop")
        assert stop_cli.wait_for_service(timeout_sec=2.0)
        stop_fut = stop_cli.call_async(Trigger.Request())
        until(stop_fut.done)
        assert stop_fut.result().success is True
        until(fh_fut2.done)
        assert fh_fut2.result().stop_reason == "cancelled"
        assert rpc.fc_enabled is False
        until(lambda: not node.busy)

        node.destroy_client(z_cli)
        node.destroy_client(fh_cli)
        node.destroy_client(stop_cli)
    finally:
        executor.shutdown(timeout_sec=3.0)
        spin_thread.join(3.0)
        node.motion.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
