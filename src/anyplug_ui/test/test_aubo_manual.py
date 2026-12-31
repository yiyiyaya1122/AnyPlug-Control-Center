"""No controller access. Every transport call is intercepted."""
from dataclasses import replace
from math import radians
from types import SimpleNamespace
from time import monotonic

import pytest
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
from aubo_driver import engine as m
from anyplug_ui.aubo_control import AuboPanel, Review

IP = "192.0.2.1"
ZERO = (0.,)*6
DATA = dict(address=IP, model="aubo_iS7", variant="P0", simulation=False, position=ZERO, tcp=ZERO,
            safety="Normal", mode="Running", operational_mode="Manual")
GUARDS = dict(runtime="Stopped", operation="Manual", steady=True, inside=True, queue=0, exec=-1,
              handguide=False, fraction=.5, tcp_speed_limit=4.3, offset=ZERO, lower=[-3.]*6, upper=[3.]*6)
REQ = m.Request("MoveJ", IP, ZERO, ZERO, (radians(1),)+ZERO[1:], 1.)


@pytest.fixture(autouse=True)
def isolated(monkeypatch):
    monkeypatch.setattr(m, "station", lambda: IP)
    monkeypatch.setattr(m, "sample", lambda ip: DATA)
    monkeypatch.setattr(m, "_guards", lambda ip: GUARDS)
    monkeypatch.setattr(m, "_post", lambda *_: pytest.fail("Unexpected RPC"))


@pytest.mark.parametrize("change", [dict(safety="RobotEmergencyStop"), dict(simulation=True),
                                    dict(mode="Idle"), dict(position=(.1,)*6), dict(variant="P1")])
def test_state_lock(monkeypatch, change):
    monkeypatch.setattr(m, "sample", lambda ip: dict(DATA, **change))
    with pytest.raises(ValueError):
        m.SingleCommand(REQ).run()


@pytest.mark.parametrize("change", [dict(queue=1), dict(exec=4), dict(operation="Automatic"),
                                    dict(inside=False), dict(runtime="Running"), dict(steady=False)])
def test_guard_lock(monkeypatch, change):
    monkeypatch.setattr(m, "_guards", lambda ip: dict(GUARDS, **change))
    with pytest.raises(ValueError):
        m.SingleCommand(REQ).run()


def test_local_restricted_mode_passes_preflight_but_automatic_does_not():
    m.guard(dict(GUARDS, operation="Disabled"), "MoveJ")
    with pytest.raises(ValueError, match="Manual or local restricted"):
        m.guard(dict(GUARDS, operation="Automatic"), "MoveJ")


def test_single_send_and_cancel(monkeypatch):
    cancelled = m.SingleCommand(REQ)
    assert cancelled.stop() == "Cancelled"
    with pytest.raises(ValueError):
        cancelled.run()
    writes = []
    def post(ip, msg):
        writes.append(msg)
        raise TimeoutError("no response")
    monkeypatch.setattr(m, "_post", post)
    cmd = m.SingleCommand(REQ)
    with pytest.raises(TimeoutError):
        cmd.run()
    with pytest.raises(ValueError):
        cmd.run()
    assert len(writes) == 1
    assert writes[0]["method"] == "rob1.MotionControl.moveJoint"
    assert writes[0]["params"] == [REQ.target, radians(10), radians(1), 0., 0.]


def test_limits_and_ik(monkeypatch):
    for req in (replace(REQ, target=(.2,)*6), replace(REQ, speed=100), replace(REQ, target=ZERO),
                replace(REQ, action="MoveL", target=(.1,)*6), replace(REQ, target=(float("nan"),)*6)):
        with pytest.raises(ValueError):
            m.SingleCommand(req).run()
    def ik(ip, msg):
        assert msg["method"] == "rob1.RobotAlgorithm.inverseKinematics"
        return dict(jsonrpc="2.0", id=1, result=[ZERO, -1])
    monkeypatch.setattr(m, "_post", ik)
    with pytest.raises(ValueError, match="IK"):
        m.SingleCommand(replace(REQ, action="MoveL", target=(.002,)+ZERO[1:])).run()


@pytest.fixture(scope="session")
def qt_app():
    # Keep one QApplication alive across subsequent VTK and panel tests.
    return QApplication.instance() or QApplication([])


def test_panel_review(tmp_path, monkeypatch, qt_app):
    app = qt_app
    monkeypatch.setenv("ANYPLUG_AUBO_MANUAL", "true")
    profile = dict(model="aubo_is7", configuration=dict(address=IP))
    b = SimpleNamespace(legacy=True, managed=True, manager_time=monotonic(), manager_busy=False,
                        available=lambda role: True, managed_device=lambda role:
                        dict(active=profile, state="Ready", age_ms=20))
    panel = AuboPanel(tmp_path, b)
    panel.joints.line.setText("1,0,0,0,0,0")
    for mode, allowed in [("PowerOff", panel.power), ("Idle", panel.enable), ("Running", panel.joints.move)]:
        panel.update_sample(None, dict(DATA, mode=mode))
        assert allowed.isEnabled()
    panel.joints.line.setText("1,0,0,0,0,0")
    assert panel.make_request("MoveJ") == REQ
    panel.tcp.line.setText("0,0,2,0,0,0")
    assert panel.make_request("MoveL").target == (0., 0., .002, 0., 0., 0.)
    def cancel():
        dialog = app.activeModalWidget()
        assert isinstance(dialog, Review)
        dialog.confirm.click()
        assert not dialog.approved
        dialog.reject()
    QTimer.singleShot(20, cancel)
    panel.joints.move.click()
    assert panel.command is None and "nothing sent" in panel.result.text()
    launched = []
    monkeypatch.setattr(panel, "launch", lambda fn, stop: launched.append((fn, stop)))
    monkeypatch.setattr("anyplug_ui.aubo_control.Review", lambda *args: pytest.fail("MoveL must not open a dialog"))
    panel.tcp.move.click()
    assert len(launched) == 1 and panel.command.req.action == "MoveL"
    assert panel.command.req.target == (0., 0., .002, 0., 0., 0.)
    panel.tcp.move.click()
    assert len(launched) == 1
    panel.command = None
    panel.refresh_actions()
    for action, mode, button in (("Power on", "PowerOff", panel.power), ("Enable", "Idle", panel.enable)):
        panel.command = None
        panel.update_sample(None, dict(DATA, mode=mode))
        count = len(launched)
        button.click()
        assert len(launched) == count + 1 and panel.command.req.action == action
    panel.command = None
    panel.update_sample(None, DATA)
    requests = []
    monkeypatch.setattr(panel, "review", lambda action, override=None: requests.append((action, override)))
    assert panel.step.value() == 10. and panel.step.maximum() == 100.
    panel.step.setValue(2.)
    panel.nudges[0, -1].click()
    assert requests == [("MoveL", (-.002, 0., 0., 0., 0., 0.))]
    panel.tcp.line.setText("wrong input")
    with pytest.raises(ValueError):
        panel.make_request("MoveL")
    b.manager_time -= 5
    panel.update_sample(None, DATA)
    assert panel.tcp.move.isEnabled() and "stale" in panel.blocker().lower()
    b.manager_time = monotonic()
    panel.update_sample(None, dict(DATA, safety="RobotEmergencyStop"))
    assert not panel.power.isEnabled() and not panel.enable.isEnabled()
    assert panel.joints.move.isEnabled() and panel.tcp.move.isEnabled()
    assert "RobotEmergencyStop" in panel.blocker()
    panel.close()


def test_movel_checks_active_controller_speed(monkeypatch):
    req = replace(REQ, action="MoveL", target=(.002,)+ZERO[1:], speed=4300.)
    monkeypatch.setattr(m, "_params", lambda req, guards: [req.target, .02, req.speed/1000., 0., 0.])
    monkeypatch.setattr(m, "_guards", lambda ip: dict(GUARDS, tcp_speed_limit=.25))
    with pytest.raises(ValueError, match="250 mm/s"):
        m.SingleCommand(req).run()
    monkeypatch.setattr(m, "_guards", lambda ip: GUARDS)
    def accept(ip, msg):
        assert msg["method"] == "rob1.MotionControl.moveLine"
        assert msg["params"][2] == 4.3
        monkeypatch.setattr(m, "sample", lambda ip: dict(DATA, tcp=req.target))
        return dict(jsonrpc="2.0", id=1, result=0)
    monkeypatch.setattr(m, "_post", accept)
    assert "target reached" in m.SingleCommand(req).run()


@pytest.mark.parametrize("action,method,params,updates", [
    ("Disable", "rob1.RobotManage.lockRobotBrake", [], {"mode": "Idle"}),
    ("Start drag", "rob1.RobotManage.handguideMode", [[1,1,1,1,1,1], []], {"handguide": True}),
    ("Stop drag", "rob1.RobotManage.exitHandguideMode", [], {"handguide": False}),
    ("Set speed", "rob1.MotionControl.setSpeedFraction", [.2], {"speed_fraction": .2}),
    ("Clear alarm", "rob1.RobotManage.setUnlockProtectiveStop", [], {"safety": "Normal"}),
])
def test_maintenance_mapping(monkeypatch, action, method, params, updates):
    data = dict(DATA, handguide=action == "Stop drag", speed_fraction=.5,
                safety="ProtectiveStop" if action == "Clear alarm" else "Normal")
    monkeypatch.setattr(m, "sample", lambda ip: dict(data))
    monkeypatch.setattr(m, "_guards", lambda ip: dict(GUARDS, handguide=data["handguide"]))
    def post(ip, msg):
        assert msg["method"] == method and msg["params"] == params
        data.update(updates)
        return dict(jsonrpc="2.0", id=1, result=0)
    monkeypatch.setattr(m, "_post", post)
    req = replace(REQ, action=action, target=(), speed=0., fraction=.2 if action == "Set speed" else 0.)
    assert m.SingleCommand(req).run()


def test_clear_alarm_cannot_clear_estop_and_noop_is_readonly(monkeypatch):
    req = replace(REQ, action="Clear alarm", target=(), speed=0.)
    assert m.SingleCommand(req).run() == "No protective stop is active"
    monkeypatch.setattr(m, "sample", lambda ip: dict(DATA, safety="RobotEmergencyStop"))
    with pytest.raises(ValueError, match="safety"):
        m.SingleCommand(req).run()


def test_robot_card_maintenance_controls(tmp_path, monkeypatch, qt_app):
    monkeypatch.setenv("ANYPLUG_AUBO_MANUAL", "true")
    profile = dict(model="aubo_is7", configuration=dict(address=IP))
    b = SimpleNamespace(legacy=True, managed=True, manager_time=monotonic(), manager_busy=False,
                        available=lambda role: True, managed_device=lambda role:
                        dict(active=profile, state="Ready", age_ms=20))
    panel = AuboPanel(tmp_path, b)
    panel.update_sample(None, dict(DATA, handguide=False, speed_fraction=.5))
    assert panel.disable.isEnabled() and panel.start_drag.isEnabled() and panel.set_speed.isEnabled()
    assert not panel.stop_drag.isEnabled() and not panel.clear.isEnabled()
    assert panel.global_speed.value() == 20 and "50 %" in panel.fraction_feedback.text()
    assert panel.make_request("Set speed").fraction == .2
    panel.update_sample(None, dict(DATA, handguide=True))
    assert panel.stop_drag.isEnabled() and not panel.start_drag.isEnabled()
    assert not panel.disable.isEnabled() and not any(b.isEnabled() for b in panel.nudges.values())
    panel.update_sample(None, dict(DATA, safety="ProtectiveStop"))
    assert panel.clear.isEnabled() and not panel.set_speed.isEnabled()
    panel.update_sample(None, dict(DATA, safety="RobotEmergencyStop"))
    assert not any(b.isEnabled() for b in panel.actions)
    panel.close()


def test_step_frame_converts_view_and_tool_to_base(tmp_path, monkeypatch, qt_app):
    monkeypatch.setenv("ANYPLUG_AUBO_MANUAL", "true")
    from PyQt5.QtCore import QObject, pyqtSignal
    from anyplug_ui.scene import RobotScene
    class Scene(QObject):
        view_changed = pyqtSignal()
        azimuth = 90.
        def set_step_frame(self, name):
            self.frame = name
        def step_rotation(self, name):
            return RobotScene.step_rotation(self, name)
    scene = Scene()
    profile = dict(model="aubo_is7", configuration=dict(address=IP))
    b = SimpleNamespace(legacy=True, managed=True, manager_time=monotonic(), manager_busy=False,
                        available=lambda role: True, managed_device=lambda role:
                        dict(active=profile, state="Ready", age_ms=20))
    panel = AuboPanel(tmp_path, b, scene)
    panel.update_sample(None, DATA)
    assert panel.step.value() == 10. and panel.step.maximum() == 100.
    panel.step.setValue(2.)
    requests = []
    monkeypatch.setattr(panel, "review", lambda action, override=None: requests.append(override))
    assert panel.step_frame.currentData() == "View"
    panel.nudges[0,1].click()
    assert requests[-1][:3] == pytest.approx((0,.002,0), abs=1e-12)
    panel.step_frame.setCurrentIndex(1)
    panel.nudges[0,1].click()
    assert requests[-1][:3] == pytest.approx((.002,0,0))
    panel.data = dict(DATA, tcp=(0.,0.,0.,0.,0.,radians(90)))
    panel.step_frame.setCurrentIndex(2)
    panel.nudges[0,1].click()
    assert requests[-1][:3] == pytest.approx((0,.002,0), abs=1e-12)
    panel.step_frame.setCurrentIndex(0)
    scene.azimuth = 180.
    scene.view_changed.emit()
    panel.nudges[0,1].click()
    assert requests[-1][:3] == pytest.approx((-.002,0,0), abs=1e-12)
    assert scene.frame == "View"
    panel.close()


def test_100mm_move_and_slow_completion_budget():
    req = replace(REQ, action="MoveL", target=(.1,0.,0.,0.,0.,0.), speed=1.)
    m.check_target(req)
    assert m.completion_timeout(req, .5) > 400.
    assert m.completion_timeout(req, .01) > 20000.
    with pytest.raises(ValueError):
        m.check_target(replace(req, target=(.101,0.,0.,0.,0.,0.)))


def test_line_preflight_checks_full_100mm_path(monkeypatch):
    req = replace(REQ, action="MoveL", target=(.1,0.,0.,0.,0.,0.), speed=10.)
    targets = []
    def ik(ip, message):
        assert message["method"] == "rob1.RobotAlgorithm.inverseKinematics"
        targets.append(message["params"][1])
        return dict(jsonrpc="2.0", id=1, result=[(.2,)*6, 0])
    monkeypatch.setattr(m, "_post", ik)
    params = m._params(req, GUARDS)
    assert len(targets) == 10
    assert targets[-1] == pytest.approx(req.target)
    assert params == [req.target, .02, .01, 0., 0.]


def test_motion_wait_tracks_feedback_not_fixed_duration(monkeypatch):
    import anyplug_ui.aubo_ros as ros
    from concurrent.futures import Future
    cmd=ros.RosCommand(REQ)
    future=Future()
    clock=[100.]
    monkeypatch.setattr(ros, 'monotonic', lambda: clock[0])
    class HealthyEvent:
        def set(self): pass
        def wait(self, timeout):
            clock[0] += 5.
            cmd.last_feedback=clock[0]
            if clock[0] > 140.:
                future.set_result('finished')
                return True
            return False
    monkeypatch.setattr(ros, 'Event', HealthyEvent)
    assert cmd.wait_motion_result(future) == 'finished'
    assert clock[0] > 130.
    class StaleEvent:
        def set(self): pass
        def wait(self, timeout):
            clock[0] += 7.
            return False
    monkeypatch.setattr(ros, 'Event', StaleEvent)
    with pytest.raises(ValueError, match='feedback timed out'):
        cmd.wait_motion_result(Future())


@pytest.mark.parametrize('before,action,after', [
    ('Disabled','Automatic mode','Automatic'), ('Manual','Automatic mode','Automatic'),
    ('Automatic','Manual mode','Manual')])
def test_operational_mode_rpc_and_readback(monkeypatch, before, action, after):
    data=dict(DATA, operational_mode=before)
    monkeypatch.setattr(m,'sample',lambda ip: dict(data))
    monkeypatch.setattr(m,'_guards',lambda ip: dict(GUARDS,operation=before))
    writes=[]
    def post(ip,msg):
        writes.append(msg)
        assert msg['method']=='rob1.RobotManage.setOperationalMode' and msg['params']==[after]
        data['operational_mode']=after
        return dict(jsonrpc='2.0', id=1, result=0)
    monkeypatch.setattr(m,'_post',post)
    req=replace(REQ, action=action, target=(), speed=0.)
    assert m.SingleCommand(req).run()==action+' confirmed'
    assert len(writes)==1


def test_mode_noop_and_busy_lock(monkeypatch):
    req=replace(REQ, action='Manual mode', target=(), speed=0.)
    assert m.SingleCommand(req).run()=='Manual mode already active'
    monkeypatch.setattr(m,'_guards',lambda ip: dict(GUARDS,queue=1))
    with pytest.raises(ValueError,match='motion pending'):
        m.SingleCommand(req).run()


def test_mode_switch_needs_readback_not_only_ack(monkeypatch):
    data=dict(DATA,operational_mode='Manual')
    monkeypatch.setattr(m,'sample',lambda ip: dict(data))
    monkeypatch.setattr(m,'_post',lambda ip,msg: dict(jsonrpc='2.0',id=1,result=0))
    clock=iter(range(100))
    monkeypatch.setattr(m,'monotonic',lambda: float(next(clock)))
    command=m.SingleCommand(replace(REQ,action='Automatic mode',target=(),speed=0.))
    command.expires=1000.
    monkeypatch.setattr(command.cancel,'wait',lambda _:False)
    with pytest.raises(TimeoutError,match='Completion not confirmed'):
        command.run()
    assert command.sent.is_set() and data['operational_mode']=='Manual'


def test_mode_selector_is_driven_by_feedback(tmp_path, monkeypatch, qt_app):
    monkeypatch.setenv('ANYPLUG_AUBO_MANUAL','true')
    profile=dict(model='aubo_is7',configuration=dict(address=IP))
    b=SimpleNamespace(legacy=True, managed=True, manager_time=monotonic(), manager_busy=False,
        available=lambda role:True, managed_device=lambda role:
        dict(active=profile,state='Ready',age_ms=20))
    panel=AuboPanel(tmp_path,b)
    launched=[]
    monkeypatch.setattr(panel,'launch',lambda fn,stop:launched.append(panel.command.req))
    panel.update_sample(None,dict(DATA,operational_mode='Disabled'))
    assert panel.mode_select.currentData()=='Disabled' and panel.mode_select.isEnabled()
    assert panel.nudges[0,1].isEnabled() and launched==[]
    panel.mode_select.setCurrentIndex(1)
    panel.mode_select.activated[int].emit(1)
    assert len(launched)==1 and launched[0].action=='Automatic mode'
    assert panel.mode_select.currentData()=='Disabled' and panel.mode_select.isEnabled()
    panel.command=None
    panel.update_sample(None,dict(DATA,operational_mode='Automatic'))
    assert panel.mode_select.currentData()=='Automatic' and panel.mode_select.isEnabled()
    assert not any(x.isEnabled() for x in panel.nudges.values())
    panel.tcp.line.setText('0,0,2,0,0,0')
    assert panel.tcp.move.isEnabled() and not panel.start_drag.isEnabled()
    panel.update_sample(None,DATA)
    assert panel.mode_select.currentData()=='Manual' and panel.nudges[0,1].isEnabled()
    assert len(launched)==1
    panel.update_sample(None,None)
    assert not panel.mode_select.isEnabled() and panel.mode_select.currentIndex()==-1
    panel.close()
