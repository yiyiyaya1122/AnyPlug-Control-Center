"""Run only with the simulation controller and task server in an isolated domain."""
import os
import time
import rclpy
from rclpy.action import ActionClient
from anyplug_interfaces.action import DoTask
from anyplug_interfaces.msg import DpiStatus

assert os.getenv("ROS_LOCALHOST_ONLY") == "1" and int(os.environ["ROS_DOMAIN_ID"]) > 0
rclpy.init()
node = rclpy.create_node("dpi_smoke")
client = ActionClient(node, DoTask, "/task_action_server")
statuses = []
node.create_subscription(DpiStatus, "/dpi/status", statuses.append, 10)
assert client.wait_for_server(timeout_sec=10.)


def wait(future, timeout=6.):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done(), "ROS request timed out"
    return future.result()


def run(name, cancel=False):
    stages = set()
    goal = DoTask.Goal()
    goal.header.frame_id = name
    handle = wait(client.send_goal_async(goal, feedback_callback=lambda f: stages.add(f.feedback.step_index)))
    assert handle.accepted
    if cancel:
        until = time.monotonic()+1.2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        assert not wait(client.send_goal_async(goal)).accepted
        assert wait(handle.cancel_goal_async()).goals_canceling
    result = wait(handle.get_result_async(), 45.)
    print(name, result.status, result.result.message, stages, flush=True)
    assert result.status == (5 if cancel else 4)
    assert result.result.success == (not cancel)
    ids = {s.stage for s in statuses if s.session_id == bytes(handle.goal_id.uuid).hex() and s.active}
    assert ids == stages
    assert stages == ({1, 2, 3} if name == "DPI_Main" and not cancel else {int(name[-1])})
    assert all(s.simulation and not s.physical_success_verified for s in statuses)


run("DPI_S1", cancel=True)
run("DPI_Main")
for task in ("DPI_S1", "DPI_S2", "DPI_S3"):
    run(task)
node.destroy_node()
rclpy.shutdown()
