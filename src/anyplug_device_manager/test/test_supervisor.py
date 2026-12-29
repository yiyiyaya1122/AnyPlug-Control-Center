import json
import os
import signal
import sys
from time import monotonic, sleep

import pytest

from anyplug_device_manager.supervisor import Supervisor


def wait_exit(item):
    deadline = monotonic() + 3
    while item.process and item.process.poll() is None and monotonic() < deadline:
        sleep(.025)


@pytest.fixture
def system(tmp_path):
    clock = [100.]
    manager = Supervisor(tmp_path / "config/devices.json", tmp_path / "logs",
                         launcher=lambda role, config: (sys.executable, "-c", "import time; time.sleep(60)"),
                         clock=lambda: clock[0])
    try:
        yield manager, clock
    finally:
        for item in manager.runtimes.values():
            if item.process and item.process.poll() is None:
                os.killpg(item.process.pid, signal.SIGKILL)
                item.process.wait()


def test_start_ready_fault_stop_and_restart(system):
    manager, clock = system
    camera = "cam_0"
    manager.save(camera, "realsense_d405", {"serial": "_230422270743"})
    manager.start(camera, False)
    item = manager.runtimes[camera]
    assert item.state == "Starting"
    manager.monitor(camera, True, (clock[0], True, "RGB available"))
    assert item.state == "Ready"
    clock[0] += 3
    manager.monitor(camera, True, (clock[0] - 3, True, "RGB available"))
    assert item.state == "Fault"
    manager.save(camera, "realsense_d405", {"serial": "352122271888"})
    manager.stop(camera, restart=True)
    assert item.state == "Stopping"
    wait_exit(item)
    manager.monitor(camera, True, None)
    assert item.state == "Restarting"
    manager.monitor(camera, False, None)
    assert item.state == "Starting"
    assert item.active["configuration"]["serial"] == "352122271888"
    manager.stop(camera)
    wait_exit(item)
    manager.monitor(camera, False, None)
    assert item.state == "Stopped"


def test_duplicate_external_and_invalid_config(system):
    manager, _ = system
    for role in ("cam_0", "cam_1"):
        manager.save(role, "realsense_d405", {"serial": "123"})
    manager.monitor("cam_0", True, None)
    assert manager.runtimes["cam_0"].state == "External"
    with pytest.raises(ValueError, match="external"):
        manager.start("cam_0", True)
    manager.start("cam_1", False)
    with pytest.raises(ValueError, match="already owns"):
        manager.start("cam_0", False)
    with pytest.raises(ValueError, match="incompatible"):
        manager.save("arm_main", "realsense_d405", {"serial": "123"})
    with pytest.raises(ValueError, match="numeric"):
        manager.save("cam_0", "realsense_d405", {"serial": "camera_B"})


def test_failed_start_and_save_durable(system):
    manager, clock = system
    manager.save("cam_0", "realsense_d405", {"serial": "123", "depth": False})
    restored = Supervisor(manager.path, manager.logs)
    assert restored.profiles == manager.profiles
    manager.start("cam_0", False)
    item = manager.runtimes["cam_0"]
    clock[0] += 25
    manager.monitor("cam_0", False, None)
    assert item.state == "Stopping"
    wait_exit(item)
    manager.monitor("cam_0", False, None)
    assert item.state == "Failed" and "timed out" in item.detail


def test_actuator_stop_guard(system):
    manager, _ = system
    manager.save("arm_main", "flexiv_rizon4", {"serial": "Rizon4-123"})
    manager.start("arm_main", False)
    assert not manager.runtimes["arm_main"].active["configuration"]["auto_enable"]
    with pytest.raises(ValueError, match="stationary"):
        manager.stop("arm_main", allowed=False)


def test_disconnected_arm_can_stop_after_confirmation_and_start_the_saved_model(system):
    from types import SimpleNamespace

    pytest.importorskip("rclpy")
    pytest.importorskip("anyplug_interfaces.srv")
    from anyplug_device_manager.node import ManagerNode

    manager, clock = system
    arm = "arm_main"
    manager.save(arm, "dobot_pulsa7", {})
    manager.start(arm, False)
    state = manager.runtimes[arm]
    last_sample = (clock[0], True, "Joint feedback")
    manager.monitor(arm, True, last_sample)
    node = SimpleNamespace(supervisor=manager, check_conflict=lambda: False, feedback={arm: last_sample},
                           tasks_idle=lambda: False, may_stop=lambda role: False,
                           queue_pulsa_disable=lambda *args, **kwargs: None)

    def request(operation):
        return ManagerNode.manage(node, SimpleNamespace(device_id=arm, operation=operation), SimpleNamespace())

    assert not request("stop_disconnected").accepted
    clock[0] += 3
    manager.monitor(arm, True, last_sample)
    assert state.state == "Fault"
    assert not request("stop").accepted
    assert not request("restart").accepted
    assert not request("stop_disconnected").accepted
    node.tasks_idle = lambda: True
    node.feedback[arm] = (clock[0], True, "Reconnected")
    assert not request("stop_disconnected").accepted
    node.feedback[arm] = last_sample
    manager.save(arm, "flexiv_rizon4", {"serial": "Rizon4-123"})
    assert state.active["model"] == "dobot_pulsa7"
    assert request("stop_disconnected").accepted
    wait_exit(state)
    manager.monitor(arm, False, None)
    assert state.state == "Stopped" and state.process is None
    manager.start(arm, False)
    assert state.active["model"] == "flexiv_rizon4"


def test_pulsa_command_uses_cr_driver_and_controller_address():
    from anyplug_device_manager.registry import command, joint_hold, validate

    profile = validate("arm_main", "dobot_pulsa7", {})
    assert profile["configuration"]["address"] == "192.168.5.1"
    argv = command("arm_main", profile)
    assert argv[:4] == ("env", "IP_address=192.168.5.1", "DOBOT_TYPE=cr5", "ros2")
    assert argv[-3:] == ("dobot_bringup", "dobot_bringup_ros2.launch.py", "auto_enable:=false")
    profile = validate("arm_main", "dobot_pulsa7", {"auto_enable": True})
    assert command("arm_main", profile)[-1] == "auto_enable:=true"
    with pytest.raises(ValueError, match="IPv4"):
        validate("arm_main", "dobot_pulsa7", {"address": "enp5s0"})
    valid, still, previous = joint_hold((0.1,) * 6, (), 6, None)
    assert valid and not still
    valid, still, _ = joint_hold((0.1,) * 6, (), 6, previous)
    assert still
    valid, moving, _ = joint_hold((0.1,) * 7, (0.0,) * 6 + (0.2,), 7, None)
    assert valid and not moving


def test_realsense_command_uses_sdk_serial_and_no_empty_launch_arguments():
    from anyplug_device_manager.registry import command, validate

    profile = validate("cam_0", "realsense_d405", {"serial": "_230422270743", "depth": False})
    argv = command("cam_0", profile)
    assert "camera_name:=cam_0" in argv and "serial_no:=_230422270743" in argv
    assert "enable_depth:=false" in argv
    assert not any(arg.endswith(":=") for arg in argv)


def test_unknown_camera_serial_is_shown_without_parsing_other_ros_lines(system):
    manager, _ = system
    log = manager.logs / "cam_0.log"
    log.write_text("Device with serial number 000000000000 is NOT found. Will Try again.\n"
                   "Node exited normally\n")
    assert manager.failure_detail("cam_0", "Driver exited") == "Camera serial 000000000000 not found; see Driver log"


def test_machine_yaml_import_merges_devices_and_keeps_launch_options(system):
    from anyplug_device_manager.machine_profile import parse_machine_profile
    from anyplug_device_manager.registry import command

    source = """
ros_domain_id: 33
flexiv:
  robot_sn: Rizon4-123
  feedback_rate: 40.0
rgi_gripper:
  port: /dev/serial/by-id/usb-tool
cameras:
  - camera_name: cam_6
    serial_no: _262622272008
    enable_depth: 'false'
    depth_module.color_profile: 640x480x30
  - camera_name: cam_skip
    enable: 'false'
"""
    manager, _ = system
    profiles, domain, skipped = parse_machine_profile(source)
    assert domain == 33 and skipped == ["cam_skip"]
    assert set(profiles) == {"arm_main", "tool_main", "cam_6"}
    assert not profiles["arm_main"]["configuration"]["auto_enable"]
    assert "feedback_rate:=40.0" in command("arm_main", profiles["arm_main"])
    camera = command("cam_6", profiles["cam_6"])
    assert "depth_module.color_profile:=640x480x30" in camera and "enable_depth:=false" in camera
    manager.store(profiles)
    assert {"cam_6"} <= {d["id"] for d in manager.snapshot()["devices"]}
    assert all(runtime.process is None for runtime in manager.runtimes.values())


def test_machine_yaml_path_defaults_to_site_file(monkeypatch, tmp_path):
    from anyplug_device_manager.machine_profile import SITE_MACHINE_YAML, machine_yaml_path

    monkeypatch.delenv("ANYPLUG_MACHINE_YAML", raising=False)
    assert machine_yaml_path() == SITE_MACHINE_YAML
    override = tmp_path / "custom.yaml"
    monkeypatch.setenv("ANYPLUG_MACHINE_YAML", str(override))
    assert machine_yaml_path() == override
    assert machine_yaml_path(str(tmp_path / "explicit.yaml")) == tmp_path / "explicit.yaml"


def test_dobot_machine_yaml_maps_controller_address_and_type():
    from anyplug_device_manager.machine_profile import parse_machine_profile
    from anyplug_device_manager.registry import command

    profiles, domain, skipped = parse_machine_profile("""
dobot:
  ip: 192.168.5.1
  robot_type: cr5
cameras:
- camera_name: cam_0
  serial_no: _218622277940
""")
    assert domain is None and skipped == []
    assert set(profiles) == {"arm_main", "cam_0"}
    assert profiles["arm_main"]["model"] == "dobot_pulsa7"
    argv = command("arm_main", profiles["arm_main"])
    assert argv[:4] == ("env", "IP_address=192.168.5.1", "DOBOT_TYPE=cr5", "ros2")
    with pytest.raises(ValueError, match="either flexiv or dobot"):
        parse_machine_profile("flexiv: {robot_sn: Rizon4-1}\ndobot: {ip: 192.168.5.1}\n")


def test_hardware_only_machine_yaml_needs_no_runtime_fields():
    from anyplug_device_manager.machine_profile import parse_machine_profile

    profiles, domain, skipped = parse_machine_profile("""
flexiv:
  feedback_rate: 40.0
  robot_sn: Rizon4-063799
rgi_gripper:
  port: /dev/serial/by-id/usb-tool
cameras:
- camera_name: cam_0
  serial_no: _218622277940
  enable_depth: 'false'
  enable_color: 'true'
""")
    assert domain is None and skipped == []
    assert set(profiles) == {"arm_main", "tool_main", "cam_0"}
    assert profiles["cam_0"]["configuration"]["serial"] == "218622277940"
    assert profiles["cam_0"]["configuration"]["depth"] is False


def test_machine_yaml_replace_and_autostart_skips_external(system, tmp_path):
    from anyplug_device_manager.machine_profile import load_machine_profile

    source = tmp_path / "anyplug.machine.yaml"
    source.write_text("""
flexiv:
  robot_sn: Rizon4-123
rgi_gripper:
  port: /dev/serial/by-id/usb-tool
cameras:
  - camera_name: cam_0
    serial_no: _111
  - camera_name: cam_2
    serial_no: _222
""")
    manager, _ = system
    manager.save("cam_6", "realsense_d405", {"serial": "333"})
    profiles, _, _ = load_machine_profile(source)
    manager.replace(profiles)
    assert set(manager.profiles) == {"arm_main", "tool_main", "cam_0", "cam_2"}
    assert "cam_6" not in manager.profiles
    manager.monitor("cam_0", True, None)
    results = {role: (accepted, message) for role, accepted, message in manager.autostart({"cam_0": True})}
    assert results["cam_0"] == (True, "External driver left in place")
    assert manager.runtimes["cam_0"].process is None
    assert results["cam_2"][0] and manager.runtimes["cam_2"].process is not None
    assert results["tool_main"][0] and manager.runtimes["tool_main"].process is not None
    assert results["arm_main"][0] and manager.runtimes["arm_main"].process is not None
    assert not manager.runtimes["arm_main"].active["configuration"]["auto_enable"]


def test_machine_import_rejects_an_invalid_entry_before_saving(system):
    from anyplug_device_manager.machine_profile import parse_machine_profile

    manager, _ = system
    manager.save("cam_0", "realsense_d405", {"serial": "123"})
    with pytest.raises(ValueError):
        manager.store(parse_machine_profile("""
cameras:
  - camera_name: cam_0
    serial_no: _456
  - camera_name: cam_invalid
    serial_no: filename
""")[0])
    assert manager.profiles["cam_0"]["configuration"]["serial"] == "123"


def test_pulsa_disable_is_required_only_for_stop_and_shutdown():
    from anyplug_device_manager.node import pulsa_disable_required

    assert pulsa_disable_required("dobot_pulsa7", "stop", 5)
    assert pulsa_disable_required("dobot_pulsa7", "stop_disconnected", 6)
    assert pulsa_disable_required("dobot_pulsa7", "shutdown", None)
    assert not pulsa_disable_required("dobot_pulsa7", "restart", 5)
    assert not pulsa_disable_required("dobot_pulsa7", "stop", 4)
    assert not pulsa_disable_required("flexiv_rizon4", "stop", 5)


def test_pulsa_stop_disables_before_the_driver_exits(monkeypatch, tmp_path):
    rclpy = pytest.importorskip("rclpy")
    srv = pytest.importorskip("anyplug_interfaces.srv")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from std_msgs.msg import String
    from anyplug_device_manager.node import DOBOT_DISABLE, DOBOT_FEED, ManagerNode
    from anyplug_interfaces.srv import ManageDevice

    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 28))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context)
    manager = ManagerNode(context=context, parameter_overrides=[
        Parameter("state_dir", value=str(tmp_path / "state")),
        Parameter("auto_start", value=False),
    ])
    helper = rclpy.create_node("anyplug_fake_pulsa_disable", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(manager)
    executor.add_node(helper)
    calls = []
    feed = helper.create_publisher(String, DOBOT_FEED, 1)

    def disable(_request, response):
        calls.append("disable")
        response.res = 0
        return response

    helper.create_service(srv.DisableRobot, DOBOT_DISABLE, disable)
    # Exercise process ownership without launching a vendor driver against a real IP.
    manager.supervisor.launcher = lambda *_: (sys.executable, "-c", "import time; time.sleep(60)")
    manager.supervisor.save("arm_main", "dobot_pulsa7", {})
    manager.supervisor.start("arm_main", False)
    state = manager.supervisor.runtimes["arm_main"]
    manager.stationary["arm_main"] = (monotonic(), True)
    manager.feedback["arm_main"] = (monotonic(), True, "Joint feedback")
    manager.dobot_mode = 5

    def wait(predicate, seconds=6):
        end = monotonic() + seconds
        while monotonic() < end and not predicate():
            feed.publish(String(data=json.dumps({"robot_mode": manager.dobot_mode or 5})))
            manager.stationary["arm_main"] = (monotonic(), True)
            executor.spin_once(timeout_sec=0.05)
        assert predicate()

    try:
        wait(lambda: manager.disable_client is not None and manager.disable_client.service_is_ready())
        reply = ManagerNode.manage(
            manager, ManageDevice.Request(device_id="arm_main", operation="restart"), ManageDevice.Response())
        assert reply.accepted and state.state == "Stopping" and calls == []
        wait_exit(state)
        manager.supervisor.monitor("arm_main", False, None)
        manager.supervisor.monitor("arm_main", False, None)
        wait(lambda: state.process is not None and state.state in ("Starting", "Ready", "Fault"))
        manager.stationary["arm_main"] = (monotonic(), True)
        reply = ManagerNode.manage(
            manager, ManageDevice.Request(device_id="arm_main", operation="stop"), ManageDevice.Response())
        assert reply.accepted and "Disabling Pulsa7" in reply.message
        assert state.process is not None and state.state != "Stopping"
        wait(lambda: calls == ["disable"] and state.state == "Stopping")
        wait_exit(state)
        manager.supervisor.monitor("arm_main", False, None)
        assert state.state == "Stopped" and state.process is None
    finally:
        if state.process and state.process.poll() is None:
            os.killpg(state.process.pid, signal.SIGKILL)
            state.process.wait()
        manager.lock.close()
        manager.destroy_node()
        helper.destroy_node()
        executor.shutdown()
        context.try_shutdown()
