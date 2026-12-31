"""AUBO requests. Pose arrays use metres and RPY radians, joints use radians.

Request.speed uses the existing editor units (degrees/s or mm/s). ROS wire speed
uses radians/s or metres/s and is converted only at the ROS boundary.
"""
from dataclasses import dataclass
from math import dist, isfinite, radians, degrees

MODE_ACTIONS = {"Manual mode": "Manual", "Automatic mode": "Automatic"}
MODES = {"Power on": ("PowerOff",), "Enable": ("Idle",),
         "MoveJ": ("Running",), "MoveL": ("Running",),
         "Disable": ("Running",), "Clear alarm": ("PowerOff", "Idle", "Running"),
         "Start drag": ("Running",), "Stop drag": ("Running",),
         "Set speed": ("Idle", "Running")}
MODES.update({action: ("PowerOff", "Idle", "Running") for action in MODE_ACTIONS})
SERVICES = {"Power on": "power_on", "Enable": "enable", "Disable": "disable",
            "Clear alarm": "clear_alarm", "Start drag": "start_drag", "Stop drag": "stop_drag",
            "Set speed": "set_speed"}
SERVICES.update({"Manual mode": "set_manual_mode", "Automatic mode": "set_automatic_mode"})
MOVES = ("MoveJ", "MoveL")
SPEEDS = {"MoveJ": (0.5, 5.), "MoveL": (1., 4300.)}
def require(ok, message):
    if not ok:
        raise ValueError(message)


def six(values):
    return (isinstance(values, (list, tuple)) and len(values) == 6 and
            all(type(x) in (float, int) and isfinite(x) for x in values))


def deviation(a, b):
    require(six(a) and six(b), "Expected six finite values.")
    return max(abs(v-w) for v, w in zip(a, b))


@dataclass(frozen=True)
class Request:
    action: str
    address: str
    joints: tuple
    tcp: tuple
    target: tuple = ()
    speed: float = 0.
    fraction: float = 0.


def check_target(req):
    require(req.action in MODES and six(req.joints) and six(req.tcp), "Invalid command or reference.")
    if req.action == "Set speed":
        require(type(req.fraction) in (float, int) and isfinite(req.fraction) and .01 <= req.fraction <= 1.,
                "Speed fraction must be in [0.01, 1.0].")
    else:
        require(req.fraction == 0., "Unexpected speed fraction.")
    if req.action not in MOVES:
        require(not req.target and not req.speed, "Unexpected target.")
        return
    lo, hi = SPEEDS[req.action]
    require(six(req.target) and lo <= req.speed <= hi, "Invalid speed or target.")
    if req.action == "MoveJ":
        require(radians(.01) < deviation(req.target, req.joints) <= radians(5.001),
                "Change a joint by more than 0.01° and at most 5° per axis.")
    else:
        length = dist(req.target[:3], req.tcp[:3])
        angle = dist(req.target[3:], req.tcp[3:])
        require(length > .00002 or angle > .0002, "Target equals the current TCP.")
        require(length <= .100001 and angle <= radians(2.001),
                "MoveL limit: 100 mm translation and 2° orientation change.")


def check_state(req, data):
    require(data["model"] == "aubo_iS7" and data["variant"] == "P0" and
            data["address"] == req.address and data["simulation"] is False, "Station identity changed.")
    safety = data["safety"]
    require(safety == "Normal" or req.action == "Clear alarm" and safety == "ProtectiveStop",
            "Blocked by safety state: " + safety)
    require(data["mode"] in MODES[req.action], "Requires " + "/".join(MODES[req.action]))
    dragging = data.get("handguide", False)
    if req.action == "Stop drag":
        require(dragging is True, "Hand-guiding is not active.")
    elif req.action != "Clear alarm":
        require(dragging is False, "Exit hand-guiding before this command.")
    require(deviation(data["position"], req.joints) < radians(.05)
            and deviation(data["tcp"], req.tcp) < .0005, "Robot pose changed. Review again.")



def from_wire(message, action):
    speed = 0.
    target = ()
    if action in MOVES:
        speed = degrees(message.speed) if action == "MoveJ" else message.speed * 1000.
        target = tuple(map(float, message.target))
    req = Request(action, message.address, tuple(map(float, message.joint_reference)),
                  tuple(map(float, message.tcp_reference)), target, speed,
                  float(message.fraction) if action == "Set speed" else 0.)
    check_target(req)
    return req


def to_wire(req, message, stamp):
    message.address = req.address
    message.joint_reference = list(req.joints)
    message.tcp_reference = list(req.tcp)
    message.issued_at = stamp
    if req.action == "Set speed":
        message.fraction = float(req.fraction)
    if req.action in MOVES:
        message.motion_type = req.action
        message.target = list(req.target)
        message.speed = radians(req.speed) if req.action == "MoveJ" else req.speed / 1000.
    return message
