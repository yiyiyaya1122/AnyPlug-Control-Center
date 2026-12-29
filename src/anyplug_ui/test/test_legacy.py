import json
import os
from collections import defaultdict
from time import monotonic
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import QPoint, QPointF, Qt
from PyQt5.QtGui import QWheelEvent
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from math import radians

from anyplug_ui.legacy import (
    LegacyBackend, allowed, axis_target, base_step, camera_roles, camera_topics, command_payload, discover_services,
    dobot_offsets, joint_targets_deg, pose_targets_mm_deg, pulsa_enabled_for_motion, pulsa_global_speed_percent,
    pulsa_joint_deltas,
)
from anyplug_ui.pages import LegacyArmPanel
from anyplug_ui.widgets import (
    CameraPreview, decode_point_cloud, frame_snapshot, probe_lines, ros_image, sample_depth,
    sample_point_cloud, sample_rgb, widget_to_image,
)


def test_devices_follow_machine_yaml_instead_of_a_fixed_camera_list():
    backend = SimpleNamespace(
        site_profiles={
            "arm_main": {"model": "flexiv_rizon4"},
            "tool_main": {"model": "dahuan_rgi"},
            "cam_0": {"model": "realsense_d405"},
            "cam_1": {"model": "realsense_d405"},
        },
        manager_snapshot={"devices": [
            {"id": "cam_3", "kind": "camera", "saved": {"model": "realsense_d405"}},
            {"id": "camera_berxel", "kind": "camera", "saved": {"model": "berxel_100e"}},
        ]},
        camera_sources={},
    )
    profile = LegacyBackend.make_profile(backend)
    assert [device.role for device in profile.devices] == ["arm_main", "tool_main", "cam_0", "cam_1"]
    assert [device.driver for device in profile.devices] == ["ROS 2", "ROS 2", "ROS 2", "ROS 2"]
    assert camera_roles(backend.site_profiles) == ("cam_0", "cam_1")


def test_camera_discovery_raw_preferred_and_depth_opt_in():
    graph = {
        "/cam_0/color/image_rect_raw/compressed": ("sensor_msgs/msg/CompressedImage",),
        "/cam_1/color/image_raw": ("sensor_msgs/msg/Image",),
        "/cam_1/depth/image_rect_raw": ("sensor_msgs/msg/Image",),
        "/camera_berxel/color/color_raw": ("sensor_msgs/msg/Image",),
        "/camera_berxel/berxel_cloudpoint": ("sensor_msgs/msg/PointCloud2",),
        "/cam_1/depth/color/points": ("sensor_msgs/msg/PointCloud2",),
    }
    sources = camera_topics(graph, ("cam_0", "cam_1", "cam_3", "camera_berxel"))
    assert set(sources) == {"cam_0", "cam_1", "cam_3", "camera_berxel"}
    assert sources["cam_0"]["RGB"][0].endswith("/compressed")
    assert set(sources["cam_1"]) == {"RGB", "Depth", "Point cloud"}
    assert sources["cam_1"]["Point cloud"][0] == "/cam_1/depth/color/points"
    assert "RGB" in sources["camera_berxel"]
    assert sources["camera_berxel"]["Point cloud"][0] == "/camera_berxel/berxel_cloudpoint"
    assert not sources["cam_3"]


def test_rgb_stride_and_depth_decoding():
    rgb = SimpleNamespace(encoding="rgb8", width=2, height=2, step=8, data=bytes(
        [255, 0, 0, 0, 255, 0, 0, 0, 0, 0, 255, 255, 255, 255, 0, 0]
    ))
    image = ros_image(rgb, "RGB")
    assert image.pixelColor(0, 0).red() == 255
    assert image.pixelColor(0, 1).blue() == 255
    depth = SimpleNamespace(encoding="16UC1", width=2, height=1, step=6,
                            is_bigendian=False, data=b"\x00\x00\xf4\x01\x00\x00")
    image = ros_image(depth, "Depth")
    assert image.pixelColor(0, 0).red() == 0
    assert image.pixelColor(1, 0).red() > 0
    assert sample_rgb(ros_image(rgb, "RGB"), 0, 0) == {"r": 255, "g": 0, "b": 0}
    assert sample_depth(depth, 1, 0) == {"depth": 500, "unit": "mm"}
    assert sample_depth(depth, 0, 0) == {"depth": None, "unit": "mm"}
    assert probe_lines("RGB", {"x": 3, "y": 4, "r": 1, "g": 2, "b": 3}) == ("x=3  y=4", "r=1  g=2  b=3")
    assert probe_lines("RGB", {"x": 1, "y": 2, "gray": 9}) == ("x=1  y=2", "gray=9")
    assert probe_lines("Depth", {"x": 1, "y": 0, "depth": 500, "unit": "mm"}) == ("x=1  y=0", "depth=500 mm")
    snapshot = frame_snapshot(SimpleNamespace(
        encoding="rgb8", width=640, height=480, header=SimpleNamespace(frame_id="cam_0_color_optical_frame"),
    ), "RGB")
    assert snapshot["resolution"] == "640 × 480"
    assert snapshot["encoding"] == "rgb8"
    assert snapshot["frame"] == "cam_0_color_optical_frame"


def _cloud_field(name, offset, datatype=7):
    return SimpleNamespace(name=name, offset=offset, datatype=datatype, count=1)


def test_organized_point_cloud_probe_reads_xyz():
    import struct

    points = (
        (0.0, 0.0, 0.4),
        (0.1, 0.0, 0.5),
        (0.0, 0.1, 0.6),
        (0.1, 0.1, 0.0),
    )
    cloud = SimpleNamespace(
        width=2, height=2, point_step=12, is_bigendian=False,
        fields=(_cloud_field("x", 0), _cloud_field("y", 4), _cloud_field("z", 8)),
        data=b"".join(struct.pack("<fff", *point) for point in points),
    )
    decoded = decode_point_cloud(cloud)
    assert decoded["organized"]
    assert sample_point_cloud(decoded, 1, 0)["xyz"] == pytest.approx((0.1, 0.0, 0.5))
    assert sample_point_cloud(decoded, 1, 1)["xyz"] is None
    assert probe_lines("Point cloud", {"x": 1, "y": 0, "xyz": (0.1, 0.0, 0.5), "rgb": None}) == (
        "x=1  y=0", "X=0.100  Y=0.000  Z=0.500",
    )


def test_camera_preview_probe_maps_mouse_to_rgb_pixel():
    app = QApplication.instance() or QApplication([])
    rgb = SimpleNamespace(encoding="rgb8", width=2, height=2, step=6, data=bytes(
        [255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 0]
    ))
    preview = CameraPreview(inspect=True)
    preview.resize(200, 200)
    preview.present_live(SimpleNamespace(role="cam_0"), "RGB", rgb)
    rect = preview.view_rect()
    pixel = widget_to_image(rect, preview._image.size(), QPointF(rect.center()))
    assert pixel is not None
    sample = preview.probe_sample(*pixel)
    assert sample["x"] in (0, 1) and sample["y"] in (0, 1)
    assert set(sample) >= {"x", "y", "r", "g", "b"}
    preview.present_live(SimpleNamespace(role="cam_0"), "Depth", SimpleNamespace(
        encoding="16UC1", width=2, height=1, step=4, is_bigendian=False, data=b"\xf4\x01\xf4\x01",
    ))
    assert preview.stream == "Depth"
    assert preview.probe_sample(0, 0)["depth"] == 500
    preview.close()
    app.processEvents()


def test_tool_buttons_stay_ready_after_a_move_command(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    backend = LegacyBackend(controls=True)
    try:
        backend.endpoints = {"rgi", "tool_init", "tool_clear", "rgi_stop"}
        backend.task_status = "idle"
        backend.readbacks = {
            "cabinet": (monotonic(), (False, True)),
            "tool": (monotonic(), (300, 90, True, 0)),
        }
        assert backend.ready("rgi")
        assert backend.execute("rgi", ("line", 300))
        assert not backend.pending
        assert backend.ready("rgi")
        assert backend.ready("tool_init")
        assert backend.execute("rgi", ("rotation", 0))
        assert backend.ready("rgi")
    finally:
        backend.close()
        app.processEvents()


def test_legacy_command_gating():
    assert axis_target("line", 300) == (300, 10024)
    assert axis_target("rotation", 90) == (-1, 90)
    assert axis_target("stop_rotation", 0) == (-1, 1024)
    with pytest.raises(ValueError):
        command_payload("joint", "nan,0,0,0,0,0,0")
    with pytest.raises(ValueError):
        command_payload("pose", "0,0,0,0,0,0,2")
    assert command_payload("mode", "pose") == ("pose",)
    assert command_payload("mode", "joint") == ("joint",)
    assert command_payload("mode", "free") == ("free",)
    with pytest.raises(ValueError):
        command_payload("mode", "pose_max")
    assert command_payload("pulsa_global_speed", (30,)) == (30,)
    with pytest.raises(ValueError):
        command_payload("pulsa_global_speed", (0,))
    assert pulsa_global_speed_percent(20) == 20
    assert pulsa_global_speed_percent(20.4) == 20
    assert pulsa_global_speed_percent(0.2) == 20
    assert pulsa_global_speed_percent("bad") is None
    timestamp = monotonic()
    readbacks = {"cabinet": (timestamp, (False, True)), "joint": (timestamp, ((0,)*7, (), ())),
                 "tool": (timestamp, (300, 90, True, 0))}
    assert allowed("joint", True, "idle", readbacks)
    assert not allowed("joint", True, "busy", readbacks)
    assert not allowed("joint", False, "idle", readbacks)
    assert not allowed("flexiv_enable", True, "idle", readbacks)
    assert allowed("flexiv_disable", True, "idle", readbacks)
    readbacks["cabinet"] = (timestamp, (False, False))
    assert allowed("flexiv_enable", True, "idle", readbacks)
    assert not allowed("flexiv_disable", True, "idle", readbacks)
    assert not allowed("joint", True, "idle", readbacks)
    readbacks["cabinet"] = (timestamp, (True, True))
    assert not allowed("rgi", True, "idle", readbacks)
    assert not allowed("flexiv_enable", True, "idle", readbacks)
    assert not allowed("flexiv_disable", True, "idle", readbacks)
    readbacks["cabinet"] = (timestamp - 2.0, (False, True))
    assert allowed("joint", True, "idle", readbacks)
    readbacks["cabinet"] = (timestamp - 4.0, (False, True))
    assert not allowed("joint", True, "idle", readbacks)
    assert allowed("rgi", True, "idle", readbacks)
    assert allowed("tool_init", True, "idle", readbacks)
    del readbacks["cabinet"]
    assert allowed("rgi", True, "idle", readbacks)
    assert allowed("tool_clear", True, "idle", readbacks)
    assert not allowed("joint", True, "idle", readbacks)


def test_pending_flexiv_command_keeps_other_buttons_ready(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    backend = LegacyBackend(controls=True)
    try:
        now = monotonic()
        backend.managed = False
        backend.task_status = "idle"
        backend.site_profiles = {"arm_main": {"model": "flexiv_rizon4"}}
        backend.endpoints = {"joint", "pose", "mode", "delta", "stop", "zero", "reset"}
        backend.readbacks = {
            "cabinet": (now, (False, True)),
            "joint": (now, ((0,) * 7, (), ())),
            "tcp": (now, (0,) * 7),
        }
        backend.pending = True
        assert backend.ready("joint")
        assert backend.ready("pose")
        assert backend.ready("mode")
        assert backend.ready("delta")
        assert backend.ready("zero")
        panel = LegacyArmPanel(backend)
        panel.refresh()
        assert panel.buttons["joint"].isEnabled()
        assert panel.buttons["pose"].isEnabled()
        assert panel.buttons["mode"].isEnabled()
        assert panel.buttons["zero"].isEnabled()
        assert panel.nudges[("x", 1)].isEnabled()
        panel.close()
    finally:
        backend.close()
        app.processEvents()


def test_pulsa_running_mode_keeps_motion_enabled():
    assert pulsa_enabled_for_motion(True, True, 5)
    assert pulsa_enabled_for_motion(True, False, 5)
    assert pulsa_enabled_for_motion(True, False, 7)
    assert pulsa_enabled_for_motion(True, False, 8)
    assert not pulsa_enabled_for_motion(True, False, 4)
    assert not pulsa_enabled_for_motion(True, False, 6)
    assert not pulsa_enabled_for_motion(True, False, 9)
    assert not pulsa_enabled_for_motion(False, True, 5)


def test_pending_pulsa_step_keeps_other_buttons_ready(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    backend = LegacyBackend(controls=True)
    try:
        now = monotonic()
        backend.managed = False
        backend.task_status = "idle"
        backend.site_profiles = {"arm_main": {"model": "dobot_pulsa7"}}
        backend.endpoints = {"delta", "stop", "pulsa_movl", "pulsa_movj", "pulsa_joints", "pulsa_disable",
                             "pulsa_drag", "pulsa_global_speed"}
        backend.readbacks = {
            "cabinet": (now, (False, True)),
            "joint": (now, ((0,) * 6, (), ())),
            "tcp": (now, (0,) * 3),
            "dobot_dashboard": (now, True),
            "dobot_mode": (now, 7),
        }
        backend.pending = True
        assert backend.ready("delta")
        assert backend.ready("pulsa_movl")
        assert backend.ready("pulsa_movj")
        assert backend.ready("pulsa_joints")
        assert backend.ready("pulsa_disable")
        assert backend.ready("pulsa_global_speed")
        assert not backend.ready("pulsa_drag")
        panel = LegacyArmPanel(backend)
        panel.refresh()
        assert panel.nudges[("x", 1)].isEnabled()
        assert panel.nudges[("y", -1)].isEnabled()
        assert panel.buttons["pulsa_movl"].isEnabled()
        assert panel.buttons["pulsa_joints"].isEnabled()
        assert panel.buttons["pulsa_disable"].isEnabled()
        assert not panel.buttons["pulsa_drag"].isEnabled()
        panel.close()
    finally:
        backend.close()
        app.processEvents()


def test_legacy_ros_images_and_motion_requests_use_simulated_servers(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    flexiv = pytest.importorskip("anyplug_interfaces.msg")
    rgi = pytest.importorskip("anyplug_interfaces.msg")
    services = pytest.importorskip("plug_interface.srv")
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Image
    from std_msgs.msg import Int32MultiArray, String
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv("ROS_DOMAIN_ID", str(190 + os.getpid() % 28))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setattr("anyplug_ui.legacy.site_machine_profiles",
                        lambda: {"arm_main": {"model": "flexiv_rizon4"},
                                 "tool_main": {"model": "dahuan_rgi"},
                                 "cam_0": {"model": "realsense_d405"}})
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("anyplug_fake_hardware", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    params = defaultdict(list)

    def serve(kind, endpoint, capture):
        def reply(request, response):
            params[endpoint].append(capture(request))
            response.success, response.message = True, "synthetic reply"
            return response
        return node.create_service(kind, endpoint, reply)

    joint_service = "/task_handle_node/arm_to_joint"
    rgi_service = "/task_handle_node/tool_dahunn_ctrl"
    serve(services.ArmToJoint, joint_service, lambda request: tuple(request.position))
    serve(services.ToolDahunnCtrl, rgi_service, lambda request: (request.grip_position, request.rot_degree))
    node.create_subscription(Int32MultiArray, "/rgi_gripper_rot_driver/end_tool_dahuan_cmd",
                             lambda msg: params["rgi_stop"].append(tuple(msg.data)), 1)
    joint = node.create_publisher(flexiv.FlexivJointState, "/robot/feedback_arm_joint", 5)
    flange = node.create_publisher(PoseStamped, "/robot/feedback_arm_flange", 5)
    pose = PoseStamped()
    pose.header.frame_id = "world"
    pose.pose.position.x, pose.pose.orientation.w = .32, 1.
    tcp = node.create_publisher(flexiv.FlexivTcpState, "/robot/feedback_arm_tcp", 5)
    modes = node.create_publisher(String, "/robot/status_mode", 5)
    reported_mode = "joint_impedance_tracking"
    wrench = (-1.75, -.127, -.249, -.131, .765, .038)
    cabinet = node.create_publisher(flexiv.FlexivState, "/cabinet/io_stat", 5)
    tool = node.create_publisher(rgi.RgiState, "/rgi_gripper_rot_driver/end_tool_dahuan_state_all", 5)
    rgb = node.create_publisher(Image, "/cam_0/color/image_rect_raw", 1)
    backend = LegacyBackend(controls=True)

    def wait(predicate, seconds=10):
        end = monotonic() + seconds
        while monotonic() < end and not predicate():
            joint.publish(flexiv.FlexivJointState(position=[0.1]*7))
            flange.publish(pose)
            tcp.publish(flexiv.FlexivTcpState(wrench_tcp=wrench))
            modes.publish(String(data=reported_mode))
            cabinet.publish(flexiv.FlexivState(is_enable=True, is_estop=False))
            tool.publish(rgi.RgiState(ready=True, pos=300, rot_deg=90))
            rgb.publish(Image(height=1, width=1, step=3, encoding="rgb8", data=[4, 50, 100]))
            executor.spin_once(timeout_sec=.012)
            QTest.qWait(20)
        assert predicate()

    try:
        wait(lambda: backend.task_status == "idle" and "joint" in backend.endpoints and "joint" in backend.readbacks)
        wait(lambda: "arm_main" in backend.flange)
        assert backend.flange["arm_main"] == ("world", "Qx,Qy,Qz,Qw", (.32, 0., 0., 0., 0., 0., 1.))
        for reported_mode, expected in (("joint_impedance_tracking", "joint_tracking"),
                                        ("cartesian_tracking", "cartesian_tracking"), ("free_drive", "free_drive")):
            wait(lambda: backend.arm_readback("arm_main").mode == expected)
        arm_state = backend.arm_readback("arm_main")
        assert arm_state.native_mode == "free_drive"
        assert arm_state.status == "enabled"
        assert arm_state.wrench == wrench
        wait(lambda: backend.ready("joint") and backend.ready("rgi"))
        assert backend.execute("joint", "0,0,0,0,0,0,0")
        wait(lambda: bool(params[joint_service]) and not backend.pending)
        assert params[joint_service][0] == (0.,)*7
        assert backend.execute("rgi", ("line", 300))
        wait(lambda: bool(params[rgi_service]) and not backend.pending)
        assert params[rgi_service][0] == (300, 10024)
        wait(lambda: backend.ready("rgi_stop"))
        assert backend.execute("rgi_stop")
        wait(lambda: bool(params["rgi_stop"]))
        assert params["rgi_stop"][0] == (-1, 1024)
        wait(lambda: backend.camera("cam_0", "RGB") is not None)
        assert ros_image(backend.camera("cam_0", "RGB"), "RGB").pixelColor(0, 0).green() == 50
    finally:
        backend.close()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        app.processEvents()


def test_flexiv_enable_and_disable_use_arm_trigger_services(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    flexiv = pytest.importorskip("anyplug_interfaces.msg")
    trigger = pytest.importorskip("std_srvs.srv")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv("ROS_DOMAIN_ID", str(190 + os.getpid() % 28))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setattr("anyplug_ui.legacy.site_machine_profiles",
                        lambda: {"arm_main": {"model": "flexiv_rizon4"}})
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("anyplug_fake_flexiv_power", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    enabled, calls = False, []

    def enable(_request, response):
        nonlocal enabled
        calls.append("enable")
        enabled = True
        response.success, response.message = True, "Robot enabled"
        return response

    def disable(_request, response):
        nonlocal enabled
        calls.append("disable")
        enabled = False
        response.success, response.message = True, "Robot disabled"
        return response

    node.create_service(trigger.Trigger, "/arm/enable", enable)
    node.create_service(trigger.Trigger, "/arm/disable", disable)
    joint = node.create_publisher(flexiv.FlexivJointState, "/robot/feedback_arm_joint", 5)
    cabinet = node.create_publisher(flexiv.FlexivState, "/cabinet/io_stat", 5)
    backend = LegacyBackend(controls=True)

    def wait(predicate):
        end = monotonic() + 10.
        while monotonic() < end and not predicate():
            joint.publish(flexiv.FlexivJointState(position=[0.1]*7))
            cabinet.publish(flexiv.FlexivState(is_enable=enabled, is_estop=False))
            executor.spin_once(timeout_sec=.012)
            QTest.qWait(20)
        assert predicate(), list(backend.events)

    try:
        wait(lambda: "flexiv_enable" in backend.endpoints and backend.ready("flexiv_enable"))
        assert not backend.ready("flexiv_disable")
        assert backend.execute("flexiv_enable")
        wait(lambda: enabled and not backend.pending and backend.ready("flexiv_disable"))
        assert not backend.ready("flexiv_enable")
        assert "Enable robot" in backend.flexiv_maintenance_reply
        assert backend.execute("flexiv_disable")
        wait(lambda: not enabled and backend.ready("flexiv_enable"))
        assert not backend.ready("flexiv_disable")
        assert calls == ["enable", "disable"]
    finally:
        backend.close()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        app.processEvents()


def test_pulsa_maintenance_and_flange_use_dobot_services(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    msgs = pytest.importorskip("anyplug_interfaces.msg")
    srv = pytest.importorskip("anyplug_interfaces.srv")
    pytest.importorskip("anyplug_interfaces.action")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv("ROS_DOMAIN_ID", str(190 + os.getpid() % 28))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("anyplug_fake_pulsa", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    mode, calls = 9, []
    wrench_feed = {}
    prefix = "/dobot_bringup_ros2"
    feed = node.create_publisher(String, prefix + "/msg/FeedInfo", 1)
    status = node.create_publisher(msgs.RobotStatus, "/dobot_msgs/msg/RobotStatus", 1)
    joints = node.create_publisher(JointState, "/joint_states_robot", 1)
    manager = node.create_publisher(String, "/anyplug/device_manager/status",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    snapshot = {"devices": [{"id": "arm_main", "kind": "arm", "state": "Ready",
                              "active": {"model": "dobot_pulsa7"}}]}

    def clear(_request, response):
        nonlocal mode
        calls.append("clear")
        mode = 4
        return response

    def enable(_request, response):
        nonlocal mode
        calls.append("enable")
        mode = 5
        return response

    def disable(_request, response):
        nonlocal mode
        calls.append("disable")
        mode = 4
        return response

    def start_drag(_request, response):
        nonlocal mode
        calls.append("start_drag")
        mode = 6
        return response

    def stop_drag(_request, response):
        nonlocal mode
        calls.append("stop_drag")
        mode = 5
        return response

    def get_pose(request, response):
        calls.append((request.user, request.tool))
        response.robot_return = "{320.0,12.0,425.0,180.0,0.0,90.0}"
        return response

    def speed_factor(request, response):
        calls.append(("speed_factor", request.ratio))
        return response

    node.create_service(srv.ClearError, prefix + "/srv/ClearError", clear)
    node.create_service(srv.EnableRobot, prefix + "/srv/EnableRobot", enable)
    node.create_service(srv.DisableRobot, prefix + "/srv/DisableRobot", disable)
    node.create_service(srv.StartDrag, prefix + "/srv/StartDrag", start_drag)
    node.create_service(srv.StopDrag, prefix + "/srv/StopDrag", stop_drag)
    node.create_service(srv.GetPose, prefix + "/srv/GetPose", get_pose)
    node.create_service(srv.SpeedFactor, prefix + "/srv/SpeedFactor", speed_factor)
    backend = LegacyBackend(controls=True, managed=True)
    backend.robot_state_visible = True

    def wait(predicate):
        end = monotonic() + 10.
        while monotonic() < end and not predicate():
            manager.publish(String(data=json.dumps(snapshot)))
            feed.publish(String(data=json.dumps({"robot_mode": mode, "speed_scaling": 20, **wrench_feed})))
            status.publish(msgs.RobotStatus(is_connected=True, is_enable=mode == 5))
            joints.publish(JointState(position=[.1]*6))
            executor.spin_once(timeout_sec=.012)
            QTest.qWait(20)
        assert predicate(), list(backend.events)

    try:
        wait(lambda: backend.pulsa_mode() == 9 and "pulsa_clear" in backend.endpoints)
        wait(lambda: backend.pulsa_global_speed() == 20)
        wait(lambda: backend.ready("pulsa_clear"))
        assert not backend.ready("pulsa_enable")
        assert backend.execute("pulsa_clear")
        wait(lambda: backend.ready("pulsa_enable"))
        assert not backend.ready("pulsa_clear")
        assert backend.execute("pulsa_enable")
        wait(lambda: backend.pulsa_mode() == 5 and not backend.pending and "arm_main" in backend.flange)
        assert [call for call in calls if isinstance(call, str)] == ["clear", "enable"]
        wait(lambda: backend.ready("pulsa_global_speed"))
        assert backend.execute("pulsa_global_speed", (30,))
        wait(lambda: ("speed_factor", 30) in calls and not backend.pending)
        assert "30%" in backend.pulsa_maintenance_reply
        assert (0, 0) in calls
        assert backend.flange["arm_main"] == ("Dobot user 0", "Rx,Ry,Rz °", (320., 12., 425., 180., 0., 90.))
        assert "Accepted" in backend.pulsa_maintenance_reply
        assert backend.arm_readback("arm_main").status == "enabled_idle"
        wait(lambda: backend.ready("pulsa_disable") and backend.ready("pulsa_drag"))
        assert not backend.ready("pulsa_enable")
        assert not backend.ready("pulsa_stop_drag")
        assert backend.execute("pulsa_drag")
        wait(lambda: backend.pulsa_mode() == 6 and backend.ready("pulsa_stop_drag"))
        assert not backend.ready("pulsa_drag")
        assert backend.ready("pulsa_disable")
        assert backend.arm_readback("arm_main").mode == "free_drive"
        assert "Stop drag" in backend.arm_control_reason()
        assert backend.execute("pulsa_stop_drag")
        wait(lambda: backend.pulsa_mode() == 5 and backend.ready("pulsa_drag"))
        assert backend.execute("pulsa_disable")
        wait(lambda: backend.pulsa_mode() == 4 and backend.ready("pulsa_enable"))
        assert not backend.ready("pulsa_disable")
        assert [call for call in calls if isinstance(call, str)] == [
            "clear", "enable", "start_drag", "stop_drag", "disable"]
        mode = 7
        wait(lambda: backend.arm_readback("arm_main").status == "running")
        running = backend.arm_readback("arm_main")
        assert running.mode == "unreported" and running.native_mode == "RobotMode 7" and not running.wrench
        estimate = {"TCP_force": [9.] * 6}
        sensor = [1., -2., 3., .04, -.05, .06]
        for invalid in (estimate, {}, {"SixForceOnline": 0, "SixForceValue": sensor},
                        {"SixForceOnline": 1, "SixForceValue": [float("nan")] * 6},
                        {"SixForceOnline": 1, "SixForceValue": sensor[:5]}):
            wrench_feed = {**estimate, "SixForceOnline": 1, "SixForceValue": sensor}
            wait(lambda: backend.arm_readback("arm_main").wrench == tuple(sensor))
            assert backend.arm_readback("arm_main").wrench_source == "Six-axis sensor · raw"
            wrench_feed = invalid
            wait(lambda: not backend.arm_readback("arm_main").wrench)
            assert not backend.force_history.get("arm_main")
        wrench_feed = {"SixForceOnline": 1, "SixForceValue": [0.] * 6}
        wait(lambda: backend.arm_readback("arm_main").wrench == (0.,) * 6)
        assert backend.force_history["arm_main"][-1][1] == (0.,) * 6
        backend.readbacks["dobot_wrench"] = (monotonic() - 2., (0.,) * 6)
        backend.update_wrench_history()
        assert not backend.force_history.get("arm_main")
        assert not backend.arm_readback("arm_main").wrench
    finally:
        backend.close()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        app.processEvents()


def test_pulsa_running_feedback_keeps_base_steps_ready(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    msgs = pytest.importorskip("anyplug_interfaces.msg")
    srv = pytest.importorskip("anyplug_interfaces.srv")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 28))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("anyplug_fake_pulsa_run", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    mode = 5
    prefix = "/dobot_bringup_ros2"
    feed = node.create_publisher(String, prefix + "/msg/FeedInfo", 1)
    status = node.create_publisher(msgs.RobotStatus, "/dobot_msgs/msg/RobotStatus", 1)
    joints = node.create_publisher(JointState, "/joint_states_robot", 1)
    tcp = node.create_publisher(msgs.ToolVectorActual, "/dobot_msgs/msg/ToolVectorActual", 1)
    manager = node.create_publisher(String, "/anyplug/device_manager/status",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    snapshot = {"devices": [{"id": "arm_main", "kind": "arm", "state": "Ready",
                              "active": {"model": "dobot_pulsa7"}}]}

    def accept(_request, response):
        response.res = 0
        return response

    node.create_service(srv.RelMovLUser, prefix + "/srv/RelMovLUser", accept)
    node.create_service(srv.MovL, prefix + "/srv/MovL", accept)
    node.create_service(srv.MovJ, prefix + "/srv/MovJ", accept)
    node.create_service(srv.RelJointMovJ, prefix + "/srv/RelJointMovJ", accept)
    node.create_service(srv.Stop, prefix + "/srv/Stop", accept)
    node.create_service(srv.DisableRobot, prefix + "/srv/DisableRobot", accept)
    node.create_service(srv.StartDrag, prefix + "/srv/StartDrag", accept)
    backend = LegacyBackend(controls=True, managed=True)

    def wait(predicate):
        end = monotonic() + 10.
        while monotonic() < end and not predicate():
            manager.publish(String(data=json.dumps(snapshot)))
            feed.publish(String(data=json.dumps({"robot_mode": mode, "speed_scaling": 20})))
            status.publish(msgs.RobotStatus(is_connected=True, is_enable=mode == 5))
            joints.publish(JointState(position=[.1] * 6))
            tcp.publish(msgs.ToolVectorActual(x=400., y=-35., z=285., rx=10., ry=20., rz=30.))
            executor.spin_once(timeout_sec=.012)
            QTest.qWait(20)
        assert predicate(), list(backend.events)

    try:
        wait(lambda: backend.ready("delta") and backend.ready("pulsa_movl") and backend.ready("pulsa_movj")
             and backend.ready("pulsa_joints") and backend.ready("pulsa_disable") and backend.ready("pulsa_drag"))
        panel = LegacyArmPanel(backend)
        panel.refresh()
        assert panel.nudges[("x", 1)].isEnabled()
        assert panel.buttons["pulsa_disable"].isEnabled()
        assert panel.buttons["pulsa_drag"].isEnabled()
        mode = 7
        wait(lambda: backend.pulsa_mode() == 7 and backend.ready("delta") and backend.ready("pulsa_disable"))
        panel.refresh()
        assert backend.ready("pulsa_movl")
        assert backend.ready("pulsa_movj")
        assert backend.ready("pulsa_joints")
        assert backend.ready("pulsa_disable")
        assert not backend.ready("pulsa_drag")
        assert panel.nudges[("x", 1)].isEnabled()
        assert panel.nudges[("x", -1)].isEnabled()
        assert panel.buttons["pulsa_movl"].isEnabled()
        assert panel.buttons["pulsa_joints"].isEnabled()
        assert panel.buttons["pulsa_disable"].isEnabled()
        assert not panel.buttons["pulsa_drag"].isEnabled()
        panel.close()
    finally:
        backend.close()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
        app.processEvents()


def test_base_step_buttons_send_one_base_frame_movel():
    assert base_step("x", 1, 10) == "0.010000,0.000000,0.000000,0.000000,0.000000,0.000000"
    assert command_payload("delta", base_step("y", -1, 5)) == (0.0, -0.005, 0.0, 0.0, 0.0, 0.0)
    assert command_payload("delta", base_step("z", 1, 1))[2] == 0.001
    with pytest.raises(ValueError):
        base_step("x", 1, 51)

    app = QApplication.instance() or QApplication([])
    calls = []

    class Fake:
        def execute(self, key, entry=None):
            calls.append((key, entry))
            return True

        def ready(self, key):
            return key == "delta"

        def arm_control_reason(self):
            return "ready"

        readbacks = {}

    panel = LegacyArmPanel(Fake())
    panel.resize(280, 640)
    panel.show()
    app.processEvents()
    assert panel.nudges[("x", 1)].text() == "+x"
    assert panel.nudges[("x", -1)].text() == "-x"
    assert panel.nudges[("x", 1)].isEnabled()
    QTest.mouseClick(panel.nudges[("x", 1)], Qt.LeftButton)
    panel.step.setValue(5)
    QTest.mouseClick(panel.nudges[("y", -1)], Qt.LeftButton)
    assert calls == [
        ("delta", "0.010000,0.000000,0.000000,0.000000,0.000000,0.000000"),
        ("delta", "0.000000,-0.005000,0.000000,0.000000,0.000000,0.000000"),
    ]
    panel.backend.ready = lambda key: False
    panel.refresh()
    assert not panel.nudges[("z", 1)].isEnabled()
    panel.close()
    panel.deleteLater()
    app.processEvents()


def test_pulsa_steps_use_the_cr_relative_move_service():
    assert dobot_offsets(command_payload("delta", base_step("x", 1, 10))) == (10, 0, 0, 0, 0, 0)
    services = {
        "/dobot_bringup_ros2/srv/RelMovLUser": ("anyplug_interfaces/srv/RelMovLUser",),
        "/dobot_bringup_ros2/srv/Stop": ("anyplug_interfaces/srv/Stop",),
        "/task_handle_node/arm_movel": ("plug_interface/srv/ArmMovel",),
    }
    pulsa = discover_services(services, "dobot_pulsa7")
    flexiv = discover_services(services, "flexiv_rizon4")
    assert set(pulsa) == {"delta", "stop"}
    assert pulsa["delta"][0].endswith("/RelMovLUser")
    assert flexiv["delta"][0].endswith("/arm_movel")
    assert "stop" not in flexiv
    drag_services = {
        **services,
        "/dobot_bringup_ros2/srv/EnableRobot": ("anyplug_interfaces/srv/EnableRobot",),
        "/dobot_bringup_ros2/srv/DisableRobot": ("anyplug_interfaces/srv/DisableRobot",),
        "/dobot_bringup_ros2/srv/StartDrag": ("anyplug_interfaces/srv/StartDrag",),
        "/dobot_bringup_ros2/srv/StopDrag": ("anyplug_interfaces/srv/StopDrag",),
        "/dobot_bringup_ros2/srv/SpeedFactor": ("anyplug_interfaces/srv/SpeedFactor",),
    }
    dragged = discover_services(drag_services, "dobot_pulsa7")
    assert dragged["pulsa_enable"][0].endswith("/EnableRobot")
    assert dragged["pulsa_disable"][0].endswith("/DisableRobot")
    assert dragged["pulsa_drag"][0].endswith("/StartDrag")
    assert dragged["pulsa_stop_drag"][0].endswith("/StopDrag")
    assert dragged["pulsa_global_speed"][0].endswith("/SpeedFactor")
    assert "pulsa_drag" not in discover_services(drag_services, "flexiv_rizon4")
    assert "pulsa_global_speed" not in discover_services(drag_services, "flexiv_rizon4")
    assert "pulsa_disable" not in discover_services(drag_services, "flexiv_rizon4")
    flexiv_power = {
        "/arm/enable": ("std_srvs/srv/Trigger",),
        "/arm/disable": ("std_srvs/srv/Trigger",),
        "/arm/zero_force_torque_sensors": ("std_srvs/srv/Trigger",),
    }
    discovered = discover_services(flexiv_power, "flexiv_rizon4")
    assert discovered["flexiv_enable"][0] == "/arm/enable"
    assert discovered["flexiv_disable"][0] == "/arm/disable"
    assert "flexiv_enable" not in discover_services(flexiv_power, "dobot_pulsa7")
    assert "flexiv_disable" not in discover_services(flexiv_power, "dobot_pulsa7")
    movl_services = {**services, "/dobot_bringup_ros2/srv/MovL": ("anyplug_interfaces/srv/MovL",)}
    assert discover_services(movl_services, "dobot_pulsa7")["pulsa_movl"][0].endswith("/MovL")
    assert "pulsa_movl" not in discover_services(movl_services, "flexiv_rizon4")
    movj_services = {**services, "/dobot_bringup_ros2/srv/MovJ": ("anyplug_interfaces/srv/MovJ",)}
    assert discover_services(movj_services, "dobot_pulsa7")["pulsa_movj"][0].endswith("/MovJ")
    assert "pulsa_movj" not in discover_services(movj_services, "flexiv_rizon4")


def test_rgi_keeps_an_endpoint_when_both_tool_services_are_present():
    both = {
        "/task_handle_node/tool_dahunn_ctrl": ("plug_interface/srv/ToolDahunnCtrl",),
        "/tool_control_service/tool_dahunn_ctrl": ("plug_interface/srv/ToolDahunnCtrl",),
        "/rgi_gripper_rot_driver/manual_init": ("std_srvs/srv/Trigger",),
        "/rgi_gripper_rot_driver/clear_alarm": ("std_srvs/srv/Trigger",),
    }
    found = discover_services(both, "flexiv_rizon4")
    assert found["rgi"][0] == "/tool_control_service/tool_dahunn_ctrl"
    assert found["tool_init"][0] == "/rgi_gripper_rot_driver/manual_init"
    legacy_only = discover_services({
        "/task_handle_node/tool_dahunn_ctrl": ("plug_interface/srv/ToolDahunnCtrl",),
    }, "flexiv_rizon4")
    assert legacy_only["rgi"][0] == "/task_handle_node/tool_dahunn_ctrl"


def test_pulsa_joint_angles_are_sent_relative_to_feedback():
    current = tuple(radians(value) for value in (0, -20, 40, 0, 30, 0))
    targets = (5, -20, 40, 0, 30, 10)
    assert joint_targets_deg("5, -20, 40, 0, 30, 10") == targets
    assert joint_targets_deg("5 -20 40 0 30 10") == targets
    assert pulsa_joint_deltas(targets, current) == pytest.approx((5, 0, 0, 0, 0, 10))
    wide = pulsa_joint_deltas((60, -20, 40, 0, 30, 0), current)
    assert wide == pytest.approx((60, 0, 0, 0, 0, 0), abs=1e-6)
    assert command_payload("pulsa_joints", (20, *wide))[1] == pytest.approx(60)
    services = {
        "/dobot_bringup_ros2/srv/RelJointMovJ": ("anyplug_interfaces/srv/RelJointMovJ",),
        "/dobot_bringup_ros2/srv/VelJ": ("anyplug_interfaces/srv/VelJ",),
    }
    found = discover_services(services, "dobot_pulsa7")
    assert found["pulsa_joints"][0].endswith("RelJointMovJ")
    assert found["pulsa_speed"][0].endswith("VelJ")
    assert "pulsa_joints" not in discover_services(services, "flexiv_rizon4")

    app = QApplication.instance() or QApplication([])
    calls = []

    class Fake:
        def execute(self, key, entry=None):
            calls.append((key, entry))
            return True

        def ready(self, key):
            return key == "pulsa_joints"

        def arm_model(self):
            return "dobot_pulsa7"

        def arm_control_reason(self):
            return "ready"

        readbacks = {"joint": (0, (current, (), ()))}

    panel = LegacyArmPanel(Fake())
    panel.resize(280, 900)
    panel.show()
    app.processEvents()
    assert panel.joint_box.isVisible()
    assert not panel.flexiv_box.isVisible()
    assert panel.pulsa_maintenance.isVisible()
    assert panel.buttons["pulsa_enable"].isVisible()
    assert panel.buttons["pulsa_disable"].isVisible()
    assert panel.buttons["pulsa_drag"].isVisible()
    assert panel.buttons["pulsa_stop_drag"].isVisible()
    assert panel.nudges[("x", 1)].isVisible()
    assert panel.buttons["stop"].isVisible()
    panel.joint_line.setText("5, -20, 40, 0, 30, 10")
    QTest.mouseClick(panel.buttons["pulsa_joints"], Qt.LeftButton)
    assert calls[0][0] == "pulsa_joints"
    assert calls[0][1][0] == 20
    assert calls[0][1][1:] == pytest.approx((5, 0, 0, 0, 0, 10))
    panel.joint_line.setText("60, -20, 40, 0, 30, 0")
    QTest.mouseClick(panel.buttons["pulsa_joints"], Qt.LeftButton)
    assert calls[1][1][1:] == pytest.approx((60, 0, 0, 0, 0, 0), abs=1e-6)
    panel.joint_line.setText("1, 2")
    QTest.mouseClick(panel.buttons["pulsa_joints"], Qt.LeftButton)
    assert len(calls) == 2
    assert "six joint angles" in panel.joint_note
    panel.close()
    panel.deleteLater()
    app.processEvents()


def test_pulsa_global_speed_requires_warning_confirmation(monkeypatch):
    app = QApplication.instance() or QApplication([])
    calls = []

    class Fake:
        def execute(self, key, entry=None):
            calls.append((key, entry))
            return True

        def ready(self, key):
            return key == "pulsa_global_speed"

        def arm_model(self):
            return "dobot_pulsa7"

        def arm_control_reason(self):
            return "ready"

        readbacks = {}
        pulsa_maintenance_reply = ""

    panel = LegacyArmPanel(Fake())
    panel.show()
    app.processEvents()
    panel.refresh()
    assert panel.global_speed.isVisible()
    assert panel.buttons["pulsa_global_speed"].isVisible()
    panel.global_speed.setValue(35)
    monkeypatch.setattr("anyplug_ui.pages.confirm_global_speed", lambda *_args, **_kwargs: False)
    QTest.mouseClick(panel.buttons["pulsa_global_speed"], Qt.LeftButton)
    assert calls == []
    monkeypatch.setattr("anyplug_ui.pages.confirm_global_speed", lambda *_args, **_kwargs: True)
    QTest.mouseClick(panel.buttons["pulsa_global_speed"], Qt.LeftButton)
    assert calls == [("pulsa_global_speed", (35,))]
    panel.close()
    panel.deleteLater()
    app.processEvents()


def test_pulsa_pose_line_sends_movl_in_mm_and_degrees():
    target = (450., -30., 400., -90., 0., -90.)
    assert pose_targets_mm_deg("450, -30, 400, -90, 0, -90") == target
    assert pose_targets_mm_deg("450 -30 400 -90 0 -90") == target
    assert command_payload("pulsa_movl", (10, *target)) == (10, *target)
    assert command_payload("pulsa_movj", (10, *target)) == (10, *target)
    with pytest.raises(ValueError):
        pose_targets_mm_deg("450, -30, 400")
    with pytest.raises(ValueError):
        command_payload("pulsa_movl", (10, 450, -30, 400, -90, 0, 400))
    with pytest.raises(ValueError):
        command_payload("pulsa_movj", (10, 450, -30, 400, -90, 0, 400))

    app = QApplication.instance() or QApplication([])
    calls = []

    class Fake:
        flange = {"arm_main": ("Dobot user 0", "Rx,Ry,Rz °", (450., -30., 400., -90., 0., -90.))}

        def execute(self, key, entry=None):
            calls.append((key, entry))
            return True

        def ready(self, key):
            return key in ("pulsa_movl", "pulsa_movj")

        def arm_model(self):
            return "dobot_pulsa7"

        def arm_control_reason(self):
            return "ready"

        readbacks = {}

    panel = LegacyArmPanel(Fake())
    panel.resize(280, 980)
    panel.show()
    app.processEvents()
    assert panel.buttons["pulsa_movl"].isVisible()
    assert panel.pose_motion.currentData() == "pulsa_movl"
    assert panel.pose_speed_label.text() == "MovL speed"
    panel.pose_line.setText("450, -30, 400, -90, 0, -90")
    QTest.mouseClick(panel.buttons["pulsa_movl"], Qt.LeftButton)
    assert calls == [("pulsa_movl", (10, *target))]
    panel.pose_motion.setCurrentIndex(1)
    app.processEvents()
    assert panel.pose_motion.currentData() == "pulsa_movj"
    assert panel.pose_speed_label.text() == "MovJ speed"
    QTest.mouseClick(panel.buttons["pulsa_movl"], Qt.LeftButton)
    assert calls[-1] == ("pulsa_movj", (10, *target))
    panel.pose_line.setText("1, 2")
    QTest.mouseClick(panel.buttons["pulsa_movl"], Qt.LeftButton)
    assert len(calls) == 2
    assert "six values" in panel.pose_note
    panel.close()
    panel.deleteLater()
    app.processEvents()


def _wheel(widget, delta=120):
    pos = QPointF(widget.rect().center())
    event = QWheelEvent(
        pos, widget.mapToGlobal(pos.toPoint()), QPoint(0, 0), QPoint(0, delta),
        Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase, False,
    )
    QApplication.sendEvent(widget, event)


def test_base_step_ignores_wheel_and_keeps_manual_edit():
    app = QApplication.instance() or QApplication([])

    class Fake:
        model = "flexiv_rizon4"

        def ready(self, key):
            return False

        def arm_model(self):
            return self.model

        def arm_control_reason(self):
            return "ready"

        readbacks = {}

    panel = LegacyArmPanel(Fake())
    panel.show()
    app.processEvents()
    assert panel.step.value() == 10
    _wheel(panel.step, 120)
    _wheel(panel.step, -120)
    assert panel.step.value() == 10
    panel.step.setFocus()
    QTest.keyClick(panel.step, Qt.Key_A, Qt.ControlModifier)
    QTest.keyClicks(panel.step, "18")
    QTest.keyClick(panel.step, Qt.Key_Return)
    app.processEvents()
    assert panel.step.value() == 18
    panel.step.stepUp()
    assert panel.step.value() == 19
    backend_model = Fake()
    backend_model.model = "dobot_pulsa7"
    panel.backend = backend_model
    panel.refresh()
    app.processEvents()
    _wheel(panel.step, 120)
    assert panel.step.value() == 19
    panel.close()
    panel.deleteLater()
    app.processEvents()


def test_motion_panel_shows_only_the_configured_arm_model():
    app = QApplication.instance() or QApplication([])

    class Fake:
        model = "flexiv_rizon4"

        def ready(self, key):
            return False

        def arm_model(self):
            return self.model

        def arm_control_reason(self):
            return "ready"

        readbacks = {}

    backend = Fake()
    panel = LegacyArmPanel(backend)
    panel.show()
    app.processEvents()
    assert panel.flexiv_box.isVisible()
    assert not panel.joint_box.isVisible()
    assert panel.flexiv_joint_line.placeholderText() == "j1, j2, j3, j4, j5, j6, j7"
    assert panel.flexiv_pose_line.placeholderText() == "x, y, z, qx, qy, qz, qw"
    assert "delta" not in panel.buttons
    assert "tool_delta" not in panel.buttons
    assert panel.nudges[("z", 1)].isVisible()
    assert panel.nudges[("z", 1)].text() == "+z"
    assert panel.flexiv_maintenance.isVisible()
    assert panel.flexiv_mode.isVisible()
    assert panel.mode.count() == 3
    assert [panel.mode.itemData(i) for i in range(panel.mode.count())] == ["pose", "joint", "free"]
    assert panel.buttons["zero"].text() == "外力清零"
    assert panel.buttons["zero"].isVisible()
    assert panel.flexiv_maintenance.y() < panel.flexiv_mode.y()
    assert panel.flexiv_mode.y() < panel.nudges[("x", 1)].y()
    assert not panel.pulsa_maintenance.isVisible()
    assert panel.buttons["flexiv_enable"].isVisible()
    assert panel.buttons["flexiv_disable"].isVisible()
    assert panel.buttons["flexiv_enable"].text() == "Enable robot"
    assert panel.buttons["flexiv_disable"].text() == "Disable robot"
    backend.model = "dobot_pulsa7"
    panel.refresh()
    assert panel.joint_box.isVisible()
    assert not panel.flexiv_box.isVisible()
    assert panel.joint_line.placeholderText() == "j1, j2, j3, j4, j5, j6"
    assert panel.pose_line.placeholderText() == "x, y, z, rx, ry, rz"
    assert panel.pulsa_maintenance.isVisible()
    assert not panel.flexiv_maintenance.isVisible()
    assert not panel.flexiv_mode.isVisible()
    assert not panel.buttons["flexiv_enable"].isVisible()
    assert panel.buttons["pulsa_enable"].text() == "Enable robot"
    assert panel.buttons["pulsa_disable"].text() == "Disable robot"
    assert panel.buttons["pulsa_drag"].text() == "Start drag"
    assert panel.buttons["pulsa_stop_drag"].text() == "Stop drag"
    assert panel.buttons["pulsa_movl"].text() == "Move to pose"
    assert panel.pose_motion.currentText() == "MovL"
    assert [panel.pose_motion.itemText(i) for i in range(panel.pose_motion.count())] == ["MovL", "MovJ"]
    backend.model = "future_arm"
    panel.refresh()
    assert not panel.joint_box.isVisible()
    assert not panel.flexiv_box.isVisible()
    assert panel.buttons["stop"].isVisible()
    panel.close()
    panel.deleteLater()
    app.processEvents()


def test_offline_stop_requires_confirmation_but_configuration_stays_available(monkeypatch):
    from PyQt5.QtCore import QObject, pyqtSignal
    from PyQt5.QtWidgets import QComboBox
    from anyplug_ui.managed import ManagedDevicePanel

    app = QApplication.instance() or QApplication([])
    calls = []

    class Backend(QObject):
        manager_reply = pyqtSignal(str, str, bool, str)
        changed = pyqtSignal()
        manager_busy = False
        manager_snapshot = {"models": {"flexiv_rizon4": {"label": "Flexiv Rizon 4"}}}

        def manager_connected(self):
            return True

        def managed_device(self, role):
            return {"id": role, "kind": "arm", "state": "Fault", "managed": True,
                    "active": {"model": "dobot_pulsa7"}, "saved": {"model": "flexiv_rizon4"},
                    "detail": "Device feedback expired", "age_ms": 4000, "stop_requires_confirmation": True}

        def request_manager(self, role, operation):
            calls.append((role, operation))

    selector = QComboBox()
    selector.addItem("Robot", "arm_main")
    panel = ManagedDevicePanel(Backend(), selector)
    panel.show()
    panel.refresh()
    assert panel.buttons["save"].isEnabled()
    assert panel.buttons["stop"].isEnabled()
    assert not panel.buttons["restart"].isEnabled()
    assert "Next start: Flexiv Rizon 4" in panel.detail.text()
    monkeypatch.setattr("anyplug_ui.managed.confirm", lambda *_args, **_kwargs: False)
    panel.buttons["stop"].click()
    assert not calls
    monkeypatch.setattr("anyplug_ui.managed.confirm", lambda *_args, **_kwargs: True)
    panel.buttons["stop"].click()
    assert calls == [("arm_main", "stop_disconnected")]
    panel.close()
    app.processEvents()


def test_controller_status_explains_estop_and_disabled_state():
    backend = SimpleNamespace(
        readbacks={"cabinet": (monotonic(), (True, False))},
        controls=True, task_status="idle", endpoints={"pose"}, site_profiles={},
    )
    assert "E-stop active" in LegacyBackend.arm_control_reason(backend)
    backend.readbacks["cabinet"] = (monotonic(), (False, False))
    assert "disabled" in LegacyBackend.arm_control_reason(backend)
    assert "Enable robot" in LegacyBackend.arm_control_reason(backend)
    backend.managed_device = lambda role: {"saved": {"model": "dobot_pulsa7"}}
    backend.readbacks = {}
    backend.endpoints = set()
    assert "Pulsa7" in LegacyBackend.arm_control_reason(backend)


def test_managed_toolbar_has_one_robot_action(monkeypatch, tmp_path):
    from PyQt5.QtWidgets import QCheckBox, QFrame, QPushButton, QToolButton
    from anyplug_ui.app import MainWindow

    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    backend = LegacyBackend(controls=True, managed=True)
    window = MainWindow(backend, tmp_path)
    try:
        bar = window.findChild(QFrame, "top")
        assert [button.text() for button in bar.findChildren(QPushButton)] == ["Stop robot"]
        assert not bar.findChildren(QToolButton)
        assert not bar.findChildren(QCheckBox)
        assert not hasattr(window, "mode_chip")
        assert "MANAGED" not in window.foot.text()
        assert "MANAGED" not in window.state_chip.text()
        assert window.pages["Settings"].workcell.isHidden()
        assert not window.stop.isEnabled()
        backend.endpoints.add("stop")
        backend.task_status = "busy"
        window.refresh()
        assert window.stop.isEnabled()
        window.stop.click()
        assert backend.stop_requested.is_set()
        window.navigate("Tasks")
        assert not hasattr(window.pages["Conveyor"], "run")
        assert not hasattr(window.pages["Diagnostics"], "trigger_fault")
        window.navigate("Robot")
        assert backend.control_role == "arm_main"
    finally:
        window.close()
        app.processEvents()


def test_managed_control_services_are_prepared_once_for_the_selected_device(monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    backend = LegacyBackend(controls=True, managed=True)
    calls = []
    monkeypatch.setattr(backend, "request_manager", lambda role, operation: calls.append((role, operation)) or True)
    try:
        backend.manager_time = monotonic()
        backend.manager_snapshot = {"devices": [
            {"id": "arm_main", "state": "Ready", "active": {"model": "dobot_pulsa7"}},
            {"id": "tool_main", "state": "Ready"},
        ]}
        backend.task_status = "idle"
        backend.set_control_page("Robot")
        backend.prepare_control_services()
        assert not calls
        backend.set_control_page("End Effector")
        backend.task_status = "busy"
        backend.prepare_control_services()
        assert not calls
        backend.task_status = "idle"
        backend.prepare_control_services()
        backend.prepare_control_services()
        assert calls == [("tool_main", "control")]
    finally:
        backend.close()
        app.processEvents()


def test_tasks_page_uses_catalog_and_unified_action_backend(monkeypatch, tmp_path):
    from anyplug_ui.app import MainWindow

    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(LegacyBackend, "spin", lambda self: None)
    monkeypatch.setattr("anyplug_ui.pages.confirm", lambda *_args, **_kwargs: True)
    backend = LegacyBackend(controls=True, managed=True)
    window = MainWindow(backend, tmp_path)
    try:
        window.navigate("Tasks")
        panel = window.pages["Tasks"].task_panel
        assert not panel.run.isEnabled()
        backend.task_status = "idle"
        backend.incoming["task_available"] = (monotonic(), True)
        backend.incoming["task_catalog"] = (monotonic(), ("CheckCamera", "InspectWorkcell"))
        backend.changed.emit()
        assert panel.selector.count() == 2
        panel.selector.setCurrentIndex(1)
        assert panel.run.isEnabled()
        assert not backend.start_task("UnlistedTask")
        panel.run.click()
        assert list(backend.task_request) == ["InspectWorkcell"]
        assert not backend.start_task("CheckCamera")
        assert not panel.run.isEnabled()
        panel.cancel.click()
        assert backend.task_cancel.is_set()
    finally:
        window.close()
        app.processEvents()
