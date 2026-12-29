"""Run with the built Task Server in an isolated ROS domain. No driver is instantiated."""
from types import SimpleNamespace
from pathlib import Path
from xml.etree import ElementTree as ET
import os
import re
import subprocess
from time import monotonic
from uuid import uuid4

import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from anyplug_interfaces.action import DoTask
from anyplug_interfaces.msg import SocketTargetObservation
from anyplug_control.control_laws import pose_from_vector
from anyplug_control.dpi_control_node import DpiControlNode
from anyplug_control.dobot_adapter import FeedbackBuffer


class VirtualArm:
    def __init__(self):
        self.tool = pose_from_vector([514.2943, -43.9915, 530.3332, -90.0049, .0005, -90.0004])
        self.buffer = FeedbackBuffer()
        self.frame_source = "feed_ids"
        self.conflicting = False
        self.stops = 0
        self.stop_client = self.movl_client = self.servop_client = SimpleNamespace(service_is_ready=lambda: True)
        self.commands = []
        self.moves = []
        self.joints_deg = np.zeros(6)
        self.movj_client = SimpleNamespace(service_is_ready=lambda: True, call_async=self.move_j)

    def move_j(self, req):
        self.moves.append(req)
        target = [getattr(req, name) for name in "abcdef"]
        if req.mode:
            self.joints_deg = np.array(target)
        else:
            self.tool = pose_from_vector(target)
        return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(res=0))

    def latest_arm(self):
        return self.tool.copy(), 5

    def now_s(self):
        return monotonic()

    def check_tool_reference(self, refresh=False):
        pass

    def send_servop(self, target):
        self.commands.append(target.copy())
        self.tool = target.copy()

    def stop(self):
        self.stops += 1

    def stopped(self):
        return True


@pytest.mark.skipif(os.getenv("ANYPLUG_BT_TEST") != "1", reason="requires installed BT plugins")
@pytest.mark.parametrize("variant", ["linear", "pose", "joint"])
def test_live_xml_with_virtual_arm(tmp_path, variant):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1" and int(os.environ["ROS_DOMAIN_ID"]) > 0
    prefix = "/test_" + uuid4().hex
    remaps = ["--ros-args"]
    for path in ["/task_action_server", "/dpi/live/start_move", "/dpi/live/execute_step",
                 "/dpi/live/heartbeat", "/dpi/live/status", "/anyplug/perception/mode",
                 "/anyplug/perception/socket_target", "/anyplug/task_catalog", "/anyplug/task_status"]:
        remaps += ["-r", path + ":=" + prefix + path]
    rclpy.init(args=["test"] + remaps)
    arm = VirtualArm()
    node = DpiControlNode(simulation=False, supports_s2=True, adapter=arm,
                          calibration=SimpleNamespace(tip_in_tool_m=np.zeros(3)))
    env = os.environ.copy()
    share = Path(get_package_share_directory("anyplug_dpi_tasks"))
    tree = ET.parse(share / "behavior_trees/dpi.xml")
    move = tree.find(".//BehaviorTree[@ID='DPI_StartPose']")[0]
    pose = move.get("target_pose")
    if pose:
        arm.tool = pose_from_vector([float(v) for v in re.split(r"[;,\s]+", pose.strip()) if v])
    if variant != "pose" or move.tag != "MoveJ" or not pose:
        # Point this child only at a temporary copy of the installed tree.
        marker = tmp_path / "share/ament_index/resource_index/packages/anyplug_dpi_tasks"
        marker.parent.mkdir(parents=True)
        marker.touch()
        temp = tmp_path / "share/anyplug_dpi_tasks"
        (temp / "behavior_trees").mkdir(parents=True)
        (temp / "bt_plugins").symlink_to(share / "bt_plugins", target_is_directory=True)
        move.tag = "MoveL" if variant == "linear" else "MoveJ"
        move.attrib.clear()
        if variant == "linear":
            move.attrib.update(speed="10", acceleration="5")
        else:
            move.attrib.update(velocity_percent="10", acceleration_percent="5")
        if variant == "joint":
            move.attrib.update(target_joint="1,2,3,4,5,6", max_joint_delta_deg="10")
        else:
            move.attrib.update(target_pose=pose or "514.2943,-43.9915,530.3332,-90.0049,0.0005,-90.0004",
                               max_distance_mm="250", max_rotation_deg="30")
        tree.write(temp / "behavior_trees/dpi.xml", encoding="utf-8")
        env["AMENT_PREFIX_PATH"] = str(tmp_path) + ":" + env["AMENT_PREFIX_PATH"]
    server = subprocess.Popen([get_package_prefix("anyplug_tasks") + "/lib/anyplug_tasks/task_server",
                               *remaps, "--params-file",
                               get_package_share_directory("anyplug_tasks") + "/config/task_server.yaml"], env=env)
    try:
        client = ActionClient(node, DoTask, "/task_action_server")
        assert client.wait_for_server(timeout_sec=6)
        start = arm.tool.copy()
        cases = [(1, "blind"), (1, "success"), (2, "success"), (1, "cancel"), (1, "loss"), (2, "moving")]
        for stage, scenario in cases if variant == "linear" else [(1, "success")]:
            arm.tool = start.copy()
            if variant == "pose":
                arm.tool[0, 3] -= .01
            arm.commands.clear()
            arm.stops = 0
            sessions, operations = set(), []
            goal = DoTask.Goal()
            goal.header.frame_id = f"DPI_S{stage}_Live"
            accepted = client.send_goal_async(goal)
            result = None
            cancel = None
            deadline = monotonic() + 26
            wait_started = None
            while monotonic() < deadline:
                now = monotonic()
                arm.buffer.push(now, arm.tool, 5)
                obs = SocketTargetObservation(valid=True, source="external_pose")
                obs.header.frame_id = "base"
                obs.header.stamp = rclpy.time.Time(seconds=now).to_msg()
                obs.pose.orientation.w = 1.
                obs.pose.position.x, obs.pose.position.y, obs.pose.position.z = start[:3, 3] + [.025, .04 if scenario == "success" else 0., 0.]
                if node.operation == "WaitSocketStationary" and scenario == "moving":
                    if wait_started is None:
                        wait_started = now
                    obs.pose.position.y += .005 * (now - wait_started)
                if node.operation not in ("StartDpiSession", "MoveL", "MoveJ") and scenario != "blind" and (scenario != "loss" or not arm.commands):
                    node._on_target(obs)
                rclpy.spin_once(node, timeout_sec=.012)
                if node.session:
                    sessions.add(node.session)
                    if not operations or operations[-1] != node.operation:
                        operations.append(node.operation)
                if accepted.done() and result is None:
                    assert accepted.result().accepted
                    result = accepted.result().get_result_async()
                if result and result.done():
                    break
                if cancel is None and ((scenario == "cancel" and arm.commands)
                                       or (wait_started and now - wait_started > .65)):
                    cancel = accepted.result().cancel_goal_async()
            assert result and result.done(), (operations, node.status)
            outcome = result.result().result
            print(scenario, operations, outcome.message, flush=True)
            assert outcome.success == (scenario == "success"), outcome.message
            assert len(sessions) == 1 and not node.session
            if scenario == "blind":
                assert operations == ["StartDpiSession", "MoveL", "WaitSocketVisible"] and not arm.commands and not arm.stops
                assert "No fresh observation" in outcome.message
                continue
            assert arm.stops == 1
            if scenario == "loss":
                assert "OBSERVATION_TIMEOUT" in outcome.message
                assert "Last tip gap" in outcome.message and "DynamicFollow" in outcome.message
                assert "Valid frames 0/0" in outcome.message
            if scenario == "moving":
                assert wait_started and "ShallowInsertion" not in operations
            if scenario == "success":
                if variant != "linear":
                    assert len(arm.moves) == 1 and arm.moves[0].mode == (variant == "joint")
                    assert "v=10" in arm.moves[0].param_value
                assert operations == ["StartDpiSession", "MoveL" if variant == "linear" else "MoveJ", "WaitSocketVisible", "DynamicFollow", "PBVSApproach"] + (
                    ["AcquireNearLock", "FineAlignment", "WaitSocketStationary", "ShallowInsertion"]
                    if stage == 2 else []) + ["EndDpiSession"]
                assert abs(arm.tool[1, 3] - start[1, 3] - .04) < .0015
                gap = start[0, 3] + .025 - arm.tool[0, 3]
                assert abs(gap - (.015 if stage == 1 else -.0015)) < (.0016 if stage == 1 else .0003)
    finally:
        server.terminate()
        server.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
