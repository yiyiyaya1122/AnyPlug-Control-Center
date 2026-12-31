"""Controller transport and guarded single-command execution, owned by the driver."""
from http.client import HTTPConnection
from ipaddress import IPv4Address
import json
from math import ceil, dist, isfinite, radians, sqrt
from pathlib import Path
from threading import Event, Lock
from time import monotonic, sleep
from .protocol import MODE_ACTIONS, MODES, MOVES, Request, check_target, check_state, require, six, deviation
from .telemetry import sample

READS = {
    "tcp_speed_limit": "rob1.RobotConfig.getLimitTcpMaxSpeed",
    "handguide": "rob1.RobotManage.isHandguideEnabled",
    "fraction": "rob1.MotionControl.getSpeedFraction",
    "runtime": "RuntimeMachine.getStatus",
    "operation": "rob1.RobotManage.getOperationalMode",
    "steady": "rob1.RobotState.isSteady",
    "inside": "rob1.RobotState.isWithinSafetyLimits",
    "queue": "rob1.MotionControl.getQueueSize",
    "exec": "rob1.MotionControl.getExecId",
    "lower": "rob1.RobotConfig.getJointMinPositions",
    "upper": "rob1.RobotConfig.getJointMaxPositions",
    "offset": "rob1.RobotConfig.getTcpOffset",
}
WRITES = {**{action: "rob1.RobotManage.setOperationalMode" for action in MODE_ACTIONS},"Power on": "rob1.RobotManage.poweron", "Enable": "rob1.RobotManage.startup",
          "MoveJ": "rob1.MotionControl.moveJoint", "MoveL": "rob1.MotionControl.moveLine",
          "Disable": "rob1.RobotManage.lockRobotBrake",
          "Clear alarm": "rob1.RobotManage.setUnlockProtectiveStop",
          "Start drag": "rob1.RobotManage.handguideMode",
          "Stop drag": "rob1.RobotManage.exitHandguideMode",
          "Set speed": "rob1.MotionControl.setSpeedFraction",
          "StopJ": "rob1.MotionControl.stopJoint", "StopL": "rob1.MotionControl.stopLine"}


def _post(address, body):
    # Direct connection. No redirects, retries, proxy or fallback method.
    conn = HTTPConnection(str(IPv4Address(address)), 9012, timeout=1.2)
    try:
        conn.request("POST", "/jsonrpc", json.dumps(body, allow_nan=False),
                     {"Content-Type": "application/json", "Connection": "close"})
        reply = conn.getresponse()
        require(reply.status == 200, f"HTTP {reply.status}")
        return json.loads(reply.read(32768))
    finally:
        conn.close()


def _message(method, params, i=1):
    return dict(jsonrpc="2.0", method=method, params=params, id=i)


def _result(row, i):
    require(isinstance(row, dict) and row.get("jsonrpc") == "2.0" and row.get("id") == i
            and "result" in row and "error" not in row, "Controller RPC failed: " + str(row)[:140])
    return row["result"]


def _guards(address):
    batch = [_message(method, [], i) for i, method in enumerate(READS.values())]
    rows = _post(address, batch)
    require(isinstance(rows, list) and len(rows) == len(batch), "Incomplete status reply.")
    results = {r["id"]: r for r in rows}
    return {name: _result(results[i], i) for i, name in enumerate(READS)}


def guard(g, action):
    if action in MODE_ACTIONS:
        require(g["operation"] in ("Manual", "Automatic", "Disabled"), "Unknown operational mode.")
    else:
        # AUBO reports Local / Manual (Restricted) as Disabled. The controller's
        # remote-control policy still decides whether the RPC is permitted.
        require(g["operation"] in ("Manual", "Disabled"),
                "Manual or local restricted mode required.")
    require(g["runtime"] == "Stopped" and g["steady"] is True and g["queue"] == 0
            and g["exec"] == -1, "Program or motion pending. Check the pendant.")
    if action in MOVES:
        require(g["inside"] is True, "Controller safety limits are not satisfied.")
        require(six(g["offset"]) and six(g["lower"]) and six(g["upper"]), "Invalid controller limits.")


def _params(req, g):
    if req.action in MODE_ACTIONS:
        return [MODE_ACTIONS[req.action]]
    if req.action == "Start drag":
        return [[1, 1, 1, 1, 1, 1], []]
    if req.action == "Set speed":
        return [req.fraction]
    if req.action not in MOVES:
        return []
    q = req.target
    if req.action == "MoveL":
        # Check intermediate IK solutions at most 10 mm apart, seeded by the previous solution.
        count = max(2, ceil(dist(req.target[:3], req.tcp[:3])/.01))
        seed = req.joints
        for index in range(1, count+1):
            target = [a+(b-a)*index/count for a,b in zip(req.tcp, req.target)]
            q, err = _result(_post(req.address, _message(
                "rob1.RobotAlgorithm.inverseKinematics", [seed, target])), 1)
            require(err == 0 and six(q), "IK failed along the requested line.")
            require(all(l <= v <= h for l, v, h in zip(g["lower"], q, g["upper"])), "IK outside joint limits.")
            seed = q
        return [req.target, .02, req.speed/1000., 0., 0.]
    require(all(l <= v <= h for l, v, h in zip(g["lower"], q, g["upper"])), "Outside joint limits.")
    return [req.target, radians(10.), radians(req.speed), 0., 0.]


def station():
    spec = json.loads((Path.home()/".config/anyplug-control/aubo-manual.json").read_text())
    address = str(IPv4Address(spec["ip"]))
    rows = [line.split() for line in Path("/proc/net/arp").read_text().splitlines()[1:]]
    require(any(len(r) == 6 and r[0] == address and int(r[2], 16) & 2 and
                r[3].lower() == spec["mac"].lower() and r[5] == spec["interface"] for r in rows),
            "Check the controller address, LAN interface and MAC.")
    return address


def completion_timeout(req, fraction):
    if req.action not in MOVES:
        return 16.
    require(isfinite(fraction) and 0 < fraction <= 1., "Global speed fraction must be positive.")
    if req.action == "MoveJ":
        distance, velocity, acceleration = deviation(req.target, req.joints), radians(req.speed), radians(10.)
    else:
        distance = dist(req.target[:3], req.tcp[:3])
        angle = dist(req.target[3:], req.tcp[3:])
        if distance < .001 and angle > .0001:
            distance = angle
        velocity, acceleration = req.speed/1000., .02
    peak = min(velocity, sqrt(max(distance, 1e-8)*acceleration))
    duration = distance/peak + peak/acceleration
    return max(16., 2.*duration/fraction + 5.)


class SingleCommand:
    def __init__(self, req, feedback=None):
        self.feedback = feedback or (lambda phase, data: None)
        self.req = req
        self.expires = monotonic() + 3.
        self.cancel = Event()
        self.sent = Event()
        self.ack = Event()
        self.lock = Lock()
        self.stop_lock = Lock()
        self.stopped = Event()
        self.stop_error = None

    def run(self):
        req = self.req
        self.feedback("checking", None)
        check_target(req)
        require(req.address == station(), "Controller address mismatch.")
        check_state(req, sample(req.address))
        if req.action == "Clear alarm" and sample(req.address)["safety"] == "Normal":
            return "No protective stop is active"
        g = _guards(req.address)
        guard(g, req.action)
        if req.action in MODE_ACTIONS and g["operation"] == MODE_ACTIONS[req.action]:
            return g["operation"] + " mode already active"
        params = _params(req, g)
        final = _guards(req.address)
        guard(final, req.action)
        if req.action == "MoveL":
            limit = final["tcp_speed_limit"]
            require(type(limit) in (float, int) and isfinite(limit) and limit > 0,
                    "Controller TCP speed limit unavailable.")
            require(req.speed / 1000. <= limit + 1e-7,
                    f"MoveL speed exceeds the controller limit ({limit * 1000:g} mm/s).")
        require(all(g[k] == final[k] for k in ("lower", "upper", "offset", "operation")), "TCP, limits or operational mode changed.")
        check_state(req, sample(req.address))
        require(station() == req.address and monotonic() < self.expires, "Preflight expired.")
        if req.action != "Stop drag" and req.action != "Clear alarm":
            require(final["handguide"] is False, "Exit hand-guiding before this command.")
        if req.action == "Stop drag":
            require(final["handguide"] is True, "Hand-guiding is not active.")
        timeout = completion_timeout(req, final["fraction"])
        with self.lock:
            require(not self.sent.is_set() and not self.cancel.is_set(), "Cancelled or already sent.")
            self.sent.set()
        try:
            rc = _result(_post(req.address, _message(WRITES[req.action], params)), 1)
        finally:
            self.ack.set()
        require(type(rc) == int and rc == 0, f"{req.action} returned {rc}. Check the pendant.")
        self.feedback("executing", None)
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            if self.cancel.wait(.15):
                require(self.stopped.wait(8.), "Stop completion unknown. Check the pendant.")
                require(self.stop_error is None, self.stop_error or "Stop failed")
                return "Cancelled · standstill confirmed"
            data = sample(req.address)
            self.feedback("executing", data)
            if req.action == "Clear alarm":
                if data["safety"] == "Normal":
                    return "Protective stop cleared"
                require(data["safety"] == "ProtectiveStop", "Safety state changed. Check the pendant.")
                continue
            require(data["safety"] == "Normal", "Safety state changed. Check the pendant.")
            if req.action not in MOVES:
                if req.action in MODE_ACTIONS:
                    reached = data.get("operational_mode") == MODE_ACTIONS[req.action]
                elif req.action in ("Start drag", "Stop drag"):
                    reached = data["handguide"] is (req.action == "Start drag")
                elif req.action == "Set speed":
                    reached = abs(data["speed_fraction"] - req.fraction) < .0001
                else:
                    expected = "Idle" if req.action in ("Power on", "Disable") else "Running"
                    reached = data["mode"] == expected
                if reached:
                    return f"{req.action} confirmed"
            else:
                require(data["mode"] == "Running", "Robot left Running mode.")
                completed = (deviation(data["position"], req.target) < .00015 if req.action == "MoveJ" else
                             dist(data["tcp"][:3], req.target[:3]) < .00002 and
                             dist(data["tcp"][3:], req.target[3:]) < .0002)
                if completed:
                    status = _guards(req.address)
                    if status["steady"] and status["queue"] == 0 and status["exec"] == -1:
                        guard(status, req.action)
                        return req.action + " · target reached"
        raise TimeoutError("Completion not confirmed. Inspect the controller.")

    def stop(self):
        require(self.req.action in MOVES, "No manual move.")
        with self.stop_lock:
            if self.stopped.is_set():
                require(self.stop_error is None, self.stop_error or "Stop failed")
                return "Standstill confirmed"
            try:
                with self.lock:
                    self.cancel.set()
                    sent = self.sent.is_set()
                if sent:
                    self.ack.wait(1.3)
                    require(station() == self.req.address, "Station mismatch. Use the pendant.")
                    action, params = (("StopJ", [radians(10.)]) if self.req.action == "MoveJ"
                                      else ("StopL", [.02, .1]))
                    rc = _result(_post(self.req.address, _message(WRITES[action], params)), 1)
                    require(type(rc) == int and rc == 0, "Stop not acknowledged. Use the pendant.")
                    deadline = monotonic() + 5.
                    while monotonic() < deadline:
                        status = _guards(self.req.address)
                        if status["steady"] and status["queue"] == 0 and status["exec"] == -1:
                            return "Standstill confirmed"
                        sleep(.1)
                    raise TimeoutError("Stop standstill not confirmed. Use the pendant.")
                return "Cancelled"
            except Exception as exc:
                self.stop_error = str(exc)
                raise
            finally:
                self.stopped.set()
