import json
import pytest
from aubo_driver import telemetry as aubo
from anyplug_device_manager.machine_profile import parse_machine_profile
from anyplug_device_manager.registry import command, identity

IP = "192.168.10.101"


def test_read_only_profile(monkeypatch):
    monkeypatch.delenv("ANYPLUG_AUBO_MANUAL", raising=False)
    profile = parse_machine_profile("aubo: {ip: 192.168.10.101}")[0]["arm_main"]
    assert identity(profile) == ("controller-ip", IP)
    assert command("arm_main", profile) == ("ros2", "launch", "aubo_driver", "aubo.launch.py",
                                           "address:=" + IP, "controls:=false")
    monkeypatch.setenv("ANYPLUG_AUBO_MANUAL", "true")
    assert command("arm_main", profile)[-1] == "controls:=true"
    for extra in [", auto_enable: true", ", method: moveJoint"]:
        with pytest.raises(ValueError):
            parse_machine_profile("aubo: {ip: 192.168.10.101" + extra + "}")


def test_fixed_queries_and_out_of_order_replies(monkeypatch):
    values = [["rob1"], "aubo_iS7", "P0", False, "PowerOff", "RobotEmergencyStop",
              [0.] * 6, [0.] * 6, [0.] * 6, False, .5, "Manual",
              True, "embedded", [1.5, -2.5, 3.5, 0.1, -0.2, 0.3]]

    class Connection:
        status = 200

        def request(self, method, path, body, headers):
            assert (method, path) == ("POST", "/jsonrpc")
            assert all(not row["params"] and row["method"].split(".")[-1] in {
                "getRobotNames", "getRobotType", "getRobotSubType", "isSimulationEnabled",
                "getRobotModeType", "getSafetyModeType", "getJointPositions", "getJointSpeeds",
                "getTcpPose", "isHandguideEnabled", "getSpeedFraction", "getOperationalMode",
                "hasTcpForceSensor", "getSelectedTcpForceSensorName", "getTcpForce"} for row in json.loads(body))

        def getresponse(self):
            return self

        def read(self, size):
            return json.dumps([dict(id=i, jsonrpc="2.0", result=value) for i, value in enumerate(values)][::-1])

        def close(self):
            pass

    monkeypatch.setattr(aubo, "HTTPConnection", lambda *a, **k: Connection())
    data = aubo.sample(IP)
    assert data["safety"] == "RobotEmergencyStop" and data["mode"] == "PowerOff"
    assert data["operational_mode"] == "Manual"
    assert data["has_tcp_force_sensor"] is True
    assert data["tcp_force_sensor"] == "embedded"
    assert data["tcp_force"] == [1.5, -2.5, 3.5, 0.1, -0.2, 0.3]

    # Arm without a TCP force sensor omits tcp_force cleanly
    values[12] = False
    values[14] = [0.] * 6
    no_ft = aubo.sample(IP)
    assert no_ft["has_tcp_force_sensor"] is False
    assert "tcp_force" not in no_ft

    for key, bad in [("operational_mode", "invalid"), ("simulation", True), ("model", "other"), ("position", [0.]*5),
                     ("velocity", [float("nan")]*6), ("address", "127.0.0.1"),
                     ("has_tcp_force_sensor", "yes"), ("tcp_force", [0.]*5), ("tcp_force", [float("nan")]*6)]:
        with pytest.raises(ValueError):
            aubo.validate_sample({**data, key: bad}, IP)
