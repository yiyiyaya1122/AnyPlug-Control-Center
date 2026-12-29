"""Two independent ROS managers, a real UI backend, no hardware clients invoked."""
import os
from time import monotonic

import rclpy
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from anyplug_device_manager.node import ManagerNode
from anyplug_interfaces.srv import ManageDevice
from anyplug_ui.legacy import LegacyBackend


def test_manager_conflict_and_recovery(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(140 + os.getpid() % 15))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    app = QApplication.instance() or QApplication([])
    ctx = Context()
    rclpy.init(context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    nodes = []

    def add_manager(name):
        manager = ManagerNode(context=ctx, parameter_overrides=[
            Parameter("state_dir", value=str(tmp_path / name)),
            Parameter("auto_start", value=False)])
        nodes.append(manager)
        executor.add_node(manager)
        return manager

    def remove(manager):
        executor.remove_node(manager)
        manager.shutdown_drivers()
        manager.destroy_node()
        nodes.remove(manager)

    def wait(predicate):
        deadline = monotonic() + 6
        while monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=.025)
            QTest.qWait(20)
        assert predicate(), ui.state

    first = add_manager("one")
    ui = LegacyBackend(controls=True, managed=True)
    try:
        wait(ui.manager_connected)
        first.supervisor.save("arm_main", "dobot_pulsa7", {})
        first.dobot_mode = 5
        first.start_pulsa_disable = lambda: (_ for _ in ()).throw(AssertionError("unowned disable"))
        assert first.queue_pulsa_disable("shutdown") is None
        second = add_manager("two")
        wait(lambda: first.manager_conflict and second.manager_conflict and ui.state == "Device Manager Conflict")
        assert not ui.manager_connected() and not ui.task_ready()
        assert not ui.request_manager("arm_main", "restart")
        assert not ui.ready("pulsa_disable")
        for manager in nodes:
            for op in ("start", "stop", "restart", "stop_disconnected", "control", "shutdown"):
                result = manager.manage(ManageDevice.Request(operation=op, device_id="arm_main"), ManageDevice.Response())
                assert not result.accepted and "conflict" in result.message
        remove(second)
        wait(lambda: not first.manager_conflict and ui.manager_connected() and ui.state == "Idle")
    finally:
        ui.close()
        for manager in list(nodes):
            remove(manager)
        executor.shutdown()
        ctx.try_shutdown()
