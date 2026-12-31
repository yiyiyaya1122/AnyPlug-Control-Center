"""Exercise real ROS2 topics, services, actions and UI clients with fake transport."""
from dataclasses import replace
from threading import Event, Thread
from time import monotonic, sleep
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.context import Context
from anyplug_interfaces.msg import AuboState
from anyplug_interfaces.srv import AuboCommand
from std_srvs.srv import Trigger
from aubo_driver import node as driver
from aubo_driver.protocol import Request, from_wire, to_wire
from anyplug_ui.aubo_ros import RosCommand

IP = '192.0.2.1'
ZERO = (0.,) * 6
REF = Request('MoveJ', IP, ZERO, ZERO, (.01,) + ZERO[1:], 1.)


def until(test, timeout=5.):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if test():
            return
        sleep(.02)
    pytest.fail('ROS2 operation timed out')


@pytest.fixture
def station(monkeypatch):
    calls = []
    hold = Event()
    data = dict(address=IP, robots=['rob1'], model='aubo_iS7', variant='P0', simulation=False,
                mode='Running', safety='Normal', operational_mode='Manual', handguide=False, speed_fraction=.5, position=list(ZERO), velocity=list(ZERO), tcp=list(ZERO))
    monkeypatch.setattr(driver.telemetry, 'sample', lambda ip: dict(data))
    monkeypatch.setattr(driver.engine, '_post', lambda *_: pytest.fail('Controller transport used by ROS test'))
    class FakeCommand:
        def __init__(self, req, feedback=None):
            self.req = req
            self.sent = Event()
            self.cancel = Event()
            self.stopped = Event()
            self.stop_error = None
            self.feedback = feedback or (lambda *args: None)
        def run(self):
            calls.append(self.req)
            if self.cancel.is_set():
                raise ValueError('Cancelled before send')
            self.sent.set()
            self.feedback('executing', data)
            deadline = monotonic() + 5.
            while hold.is_set() and not self.cancel.is_set() and monotonic() < deadline:
                sleep(.02)
            if self.cancel.is_set():
                self.stopped.wait(1.)
                return 'Cancelled · standstill confirmed'
            return 'target reached' if self.req.action in ('MoveJ', 'MoveL') else 'confirmed'
        def stop(self):
            self.cancel.set()
            self.stopped.set()
            return 'Standstill confirmed'
    monkeypatch.setattr(driver.engine, 'SingleCommand', FakeCommand)
    rclpy.init(args=[])
    node = driver.AuboDriver(address=IP, controls=True)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield node, calls, hold
    finally:
        hold.clear()
        executor.shutdown(timeout_sec=3.)
        thread.join(3.)
        node.motion.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


def test_ros_feedback_and_no_startup_command(station):
    node, calls, hold = station
    feedback = []
    subscription = node.create_subscription(AuboState, '/anyplug/aubo/robot_state', feedback.append, 5)
    until(lambda: feedback)
    assert feedback[-1].header.frame_id == 'base_link'
    assert list(feedback[-1].position) == list(ZERO)
    assert calls == []
    assert feedback[-1].operational_mode == 'Manual'
    node.destroy_subscription(subscription)


def test_services_and_motion_clients(station):
    node, calls, hold = station
    for action in ('Power on', 'Enable', 'Disable', 'Clear alarm', 'Start drag', 'Stop drag'):
        assert RosCommand(replace(REF, action=action, target=(), speed=0.)).run() == 'confirmed'
    for req in (REF, replace(REF, action='MoveL', target=(.002,) + ZERO[1:], speed=100.)):
        client = RosCommand(req)
        received = []
        client.on_feedback = lambda item: received.append(item.phase)
        assert client.run() == 'target reached'
        assert received == ['executing']
    assert [r.action for r in calls] == ['Power on', 'Enable', 'Disable', 'Clear alarm', 'Start drag', 'Stop drag', 'MoveJ', 'MoveL']
    assert calls[-1].speed == 100.
    assert RosCommand(replace(REF, action='Set speed', target=(), speed=0., fraction=.2)).run() == 'confirmed'
    assert calls[-1].fraction == .2
    assert calls[-3].speed == pytest.approx(1.)
    for action in ('Manual mode', 'Automatic mode'):
        assert RosCommand(replace(REF, action=action, target=(), speed=0.)).run() == 'confirmed'
        assert calls[-1].action == action


def test_disabled_and_stale_requests_never_dispatch(station):
    node, calls, hold = station
    node.controls = False
    with pytest.raises(ValueError, match='disabled'):
        RosCommand(replace(REF, action='Power on', target=(), speed=0.)).run()
    node.controls = True
    client = node.create_client(AuboCommand, '/anyplug/aubo/power_on')
    assert client.wait_for_service(timeout_sec=2.)
    msg = AuboCommand.Request(address=IP, joint_reference=list(ZERO), tcp_reference=list(ZERO))
    pending = client.call_async(msg)
    until(pending.done)
    assert not pending.result().success and 'Expired' in pending.result().message
    assert calls == []
    node.destroy_client(client)


def test_cancel_and_duplicate_goal(station):
    node, calls, hold = station
    hold.set()
    client = RosCommand(REF)
    outcomes = []
    thread = Thread(target=lambda: outcomes.append(client.run()))
    thread.start()
    until(lambda: node.active is not None and client.goal is not None)
    with pytest.raises(ValueError, match='rejected'):
        RosCommand(REF).run()
    assert 'standstill' in client.stop()
    thread.join(5.)
    assert not thread.is_alive()
    assert outcomes == ['Cancelled · standstill confirmed']
    assert len(calls) == 1
    until(lambda: not node.busy)


def test_public_stop_service(station):
    node, calls, hold = station
    hold.set()
    command = RosCommand(REF)
    errors = []
    def run():
        try:
            command.run()
        except ValueError as exc:
            errors.append(str(exc))
    thread = Thread(target=run)
    thread.start()
    until(lambda: node.active is not None and command.goal is not None)
    stop = node.create_client(Trigger, '/anyplug/aubo/stop')
    assert stop.wait_for_service(timeout_sec=2.)
    pending = stop.call_async(Trigger.Request())
    until(pending.done)
    assert pending.result().success
    thread.join(5.)
    assert not thread.is_alive()
    assert len(calls) == 1
    until(lambda: not node.busy)
    node.destroy_client(stop)
