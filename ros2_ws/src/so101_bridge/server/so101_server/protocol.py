"""Line protocol v2 shared with the ROS node (include/so101_bridge/protocol.hpp).

ROS -> server
    P2 <t> p0..p5          position targets, rad
    V2 <t> v0..v5          velocity targets, rad/s
    M2 <id> <mode>         switch mode: "position" | "velocity"
    R2 <id>                reset a latched fault

server -> ROS
    S2 <t> <mode> <fault> <clamp_mask> p0..p5 i0..i5   state (rad, mA)
    L2 <t> hard_min*6 hard_max*6 soft_min*6 soft_max*6 current_limit_mA*6
    A2 <id> <ok|err> <text...>                          reply to M2/R2
    E2 <t> <info|warn|error> <text...>                  event

Joint order is always JOINTS.
"""

import math
import time

JOINTS = (
    "shoulder_pan", "shoulder_lift", "elbow_flex",
    "wrist_flex", "wrist_roll", "gripper",
)
N = len(JOINTS)

MODE_POSITION = 1
MODE_VELOCITY = 2
MODE_NAMES = {MODE_POSITION: "position", MODE_VELOCITY: "velocity"}
MODE_BY_NAME = {v: k for k, v in MODE_NAMES.items()}

FAULT_NONE = 0
FAULT_OVERCURRENT_LIMITED = 1
FAULT_OVERCURRENT_TORQUE_OFF = 2
FAULT_COMM_ERROR = 3
FAULT_INTERNAL = 4
FAULT_TEXT = {
    FAULT_NONE: "none",
    FAULT_OVERCURRENT_LIMITED: "over-current: motion stopped, torque limited",
    FAULT_OVERCURRENT_TORQUE_OFF: "over-current persisted: torque disabled",
    FAULT_COMM_ERROR: "motor bus communication lost",
    FAULT_INTERNAL: "internal error",
}

MAX_LINE = 4096


def _num(x):
    return repr(float(x))


def format_state(mode, fault, clamp_mask, pos_rad, cur_ma, t=None):
    t = time.time() if t is None else t
    parts = ["S2", _num(t), str(int(mode)), str(int(fault)), str(int(clamp_mask))]
    parts += [_num(p) for p in pos_rad]
    parts += [_num(c) for c in cur_ma]
    return " ".join(parts) + "\n"


def format_limits(hard_min, hard_max, soft_min, soft_max, current_ma, t=None):
    t = time.time() if t is None else t
    parts = ["L2", _num(t)]
    for arr in (hard_min, hard_max, soft_min, soft_max, current_ma):
        parts += [_num(v) for v in arr]
    return " ".join(parts) + "\n"


def format_ack(req_id, ok, text):
    return f"A2 {req_id} {'ok' if ok else 'err'} {_clean(text)}\n"


def format_event(level, text, t=None):
    t = time.time() if t is None else t
    return f"E2 {_num(t)} {level} {_clean(text)}\n"


def _clean(text):
    return " ".join(str(text).split())


def parse_vector(fields):
    """Parse N finite floats, or return None."""
    if len(fields) != N:
        return None
    try:
        vals = [float(f) for f in fields]
    except ValueError:
        return None
    return vals if all(math.isfinite(v) for v in vals) else None


def parse_command(line):
    """Parse one ROS->server line.

    Returns (kind, payload) with kind in {"P", "V", "M", "R"} or (None, reason).
    """
    fields = line.split()
    if not fields:
        return None, "empty"
    tag = fields[0]
    if tag in ("P2", "V2"):
        vec = parse_vector(fields[2:])
        if len(fields) != 2 + N or vec is None:
            return None, f"malformed {tag}"
        return tag[0], vec
    if tag == "M2":
        if len(fields) != 3:
            return None, "malformed M2"
        return "M", (fields[1], fields[2])
    if tag == "R2":
        if len(fields) != 2:
            return None, "malformed R2"
        return "R", fields[1]
    return None, f"unknown tag {tag!r}"
