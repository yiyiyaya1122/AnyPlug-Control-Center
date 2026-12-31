"""Read-only AUBO ARCS HTTP telemetry. No command input, RPC forwarding or code upload."""
import json
from http.client import HTTPConnection, HTTPException
from ipaddress import IPv4Address
from math import cos, isfinite, sin
from time import monotonic

MODEL = "aubo_is7"
TOPIC = "/anyplug/aubo/state"
JOINT_NAMES = ("shoulder_joint", "upperArm_joint", "foreArm_joint",
               "wrist1_joint", "wrist2_joint", "wrist3_joint")
# Fixed methods and empty arguments, independent of ROS inputs.
_QUERIES = (
    ("robots", "getRobotNames"),
    ("model", "rob1.RobotConfig.getRobotType"),
    ("variant", "rob1.RobotConfig.getRobotSubType"),
    ("simulation", "rob1.RobotManage.isSimulationEnabled"),
    ("mode", "rob1.RobotState.getRobotModeType"),
    ("safety", "rob1.RobotState.getSafetyModeType"),
    ("position", "rob1.RobotState.getJointPositions"),
    ("velocity", "rob1.RobotState.getJointSpeeds"),
    ("tcp", "rob1.RobotState.getTcpPose"),
    ("handguide", "rob1.RobotManage.isHandguideEnabled"),
    ("speed_fraction", "rob1.MotionControl.getSpeedFraction"),
    ("operational_mode", "rob1.RobotManage.getOperationalMode"),
)
_FORCE_QUERIES = (
    ("has_tcp_force_sensor", "rob1.RobotConfig.hasTcpForceSensor"),
    ("tcp_force_sensor", "rob1.RobotConfig.getSelectedTcpForceSensorName"),
    ("tcp_force", "rob1.RobotState.getTcpForce"),
)
_ALL_QUERIES = _QUERIES + _FORCE_QUERIES
_BODY = json.dumps([dict(jsonrpc="2.0", id=i, method=method, params=[])
                    for i, (_, method) in enumerate(_ALL_QUERIES)]).encode()


def validate_sample(data, address):
    if (not isinstance(data, dict) or data.get("address") != address
            or data.get("robots") != ["rob1"] or data.get("model") != "aubo_iS7"
            or data.get("simulation") is not False):
        raise ValueError("Expected a physical AUBO-iS7 (rob1) at the configured address")
    for key in ("position", "velocity", "tcp"):
        values = data.get(key)
        if not (isinstance(values, list) and len(values) == 6 and
                all(type(v) in (float, int) and isfinite(v) for v in values)):
            raise ValueError(f"Invalid six-axis {key}")
    for key in ("variant", "mode", "safety"):
        if not isinstance(data.get(key), str) or not 1 <= len(data[key]) <= 64:
            raise ValueError(f"Invalid {key}")
    if "handguide" in data and type(data["handguide"]) is not bool:
        raise ValueError("Invalid hand-guiding feedback")
    if "speed_fraction" in data and not (type(data["speed_fraction"]) in (int, float)
            and isfinite(data["speed_fraction"]) and 0 <= data["speed_fraction"] <= 1.):
        raise ValueError("Invalid speed fraction")
    if "operational_mode" in data and data["operational_mode"] not in ("Manual", "Automatic", "Disabled"):
        raise ValueError("Invalid operational mode feedback")
    if "has_tcp_force_sensor" in data and type(data["has_tcp_force_sensor"]) is not bool:
        raise ValueError("Invalid TCP force sensor flag")
    if "tcp_force_sensor" in data and data["tcp_force_sensor"] is not None:
        if not isinstance(data["tcp_force_sensor"], str) or len(data["tcp_force_sensor"]) > 64:
            raise ValueError("Invalid TCP force sensor name")
    if "tcp_force" in data and data["tcp_force"] is not None:
        values = data["tcp_force"]
        if not (isinstance(values, list) and len(values) == 6 and
                all(type(v) in (float, int) and isfinite(v) for v in values)):
            raise ValueError("Invalid six-axis tcp_force")
    return data


def base_wrench_to_tcp(tcp_pose, base_wrench):
    """Convert AUBO getTcpForce() (spatial wrench at Base origin) to TCP-point wrench in TCP frame."""
    px, py, pz, rx, ry, rz = [float(v) for v in tcp_pose]
    fx, fy, fz, mx_b, my_b, mz_b = [float(v) for v in base_wrench]
    # Remove Base-origin lever arm (r_tcp x F_base) to get moment at the TCP point in Base orientation
    mx = mx_b - (py * fz - pz * fy)
    my = my_b - (pz * fx - px * fz)
    mz = mz_b - (px * fy - py * fx)
    # Rotate Base -> TCP using R^T where R = Rz(rz) * Ry(ry) * Rx(rx)
    cx, sx = cos(rx), sin(rx)
    cy, sy = cos(ry), sin(ry)
    cz, sz = cos(rz), sin(rz)
    r00, r01, r02 = cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx
    r10, r11, r12 = sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx
    r20, r21, r22 = -sy, cy * sx, cy * cx
    return [
        r00 * fx + r10 * fy + r20 * fz,
        r01 * fx + r11 * fy + r21 * fz,
        r02 * fx + r12 * fy + r22 * fz,
        r00 * mx + r10 * my + r20 * mz,
        r01 * mx + r11 * my + r21 * mz,
        r02 * mx + r12 * my + r22 * mz,
    ]


def sample(address):
    address = str(IPv4Address(address))
    conn = HTTPConnection(address, 9012, timeout=1.0)
    try:
        conn.request("POST", "/jsonrpc", _BODY, {"Content-Type": "application/json", "Connection": "close"})
        reply = conn.getresponse()
        if reply.status != 200:
            raise ValueError(f"HTTP {reply.status}")
        rows = json.loads(reply.read(16384))
    finally:
        conn.close()
    if not isinstance(rows, list) or len(rows) < len(_QUERIES):
        raise ValueError("Invalid AUBO response")
    data = {"address": address}
    optional = {}
    for row in rows:
        i = row.get("id") if isinstance(row, dict) else None
        if type(i) != int or not 0 <= i < len(_ALL_QUERIES) or row.get("jsonrpc") != "2.0":
            raise ValueError("Incomplete AUBO response")
        if i < len(_QUERIES):
            if "error" in row or "result" not in row or _QUERIES[i][0] in data:
                raise ValueError("Incomplete AUBO response")
            data[_QUERIES[i][0]] = row["result"]
        elif "error" not in row and "result" in row:
            optional[_ALL_QUERIES[i][0]] = row["result"]
    if len(data) != len(_QUERIES) + 1:
        raise ValueError("Incomplete AUBO response")
    has_ft = optional.get("has_tcp_force_sensor") is True
    ft_values = optional.get("tcp_force")
    if (has_ft and isinstance(ft_values, list) and len(ft_values) == 6 and
            all(type(v) in (float, int) and isfinite(v) for v in ft_values)):
        data["has_tcp_force_sensor"] = True
        data["tcp_force"] = base_wrench_to_tcp(data["tcp"], ft_values)
        sensor_name = optional.get("tcp_force_sensor")
        if isinstance(sensor_name, str) and sensor_name.strip():
            data["tcp_force_sensor"] = sensor_name.strip()[:64]
    elif "has_tcp_force_sensor" in optional and type(optional["has_tcp_force_sensor"]) is bool:
        data["has_tcp_force_sensor"] = False
    return validate_sample(data, address)


