"""Controller + TCP server against the simulated servo bus."""
import math
import os
import socket
import threading
import time

import pytest

from so101_server import protocol as pr
from so101_server.config import load_config
from so101_server.controller import Controller
from so101_server.hardware import FakeHardware, load_calibration_json
from so101_server.server import BridgeServer, SingleInstance

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def make(startup="position", **over):
    cfg = load_config(os.path.join(PKG, "config", "server.yaml"))
    cfg["robot"]["startup_mode"] = startup
    cfg["control"]["rate_hz"] = 200
    cfg["current"]["trip_time_s"] = 0.05
    cfg["current"]["escalate_after_s"] = 0.3
    for k, v in over.items():
        cfg["current" if k.startswith("cur_") else "control"][k.replace("cur_", "")] = v
    hw = FakeHardware(load_calibration_json(os.path.join(PKG, "config", "sim_calibration.json")))
    ctl = Controller(cfg, hw, hw.connect())
    return cfg, hw, ctl


def wait(cond, t=2.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.005)
    return False


def acks(ctl):
    out = []
    while not ctl.outbox.empty():
        out.append(ctl.outbox.get())
    return out


def test_position_goal_is_pinned_before_torque_on():
    _, hw, ctl = make(startup="velocity")
    ctl.start()
    try:
        hw.pos[0] = 1500.0                      # arm drifted while in velocity mode
        hw.goal_pos[0] = 3000.0                 # stale goal left in the register
        ctl.request_mode("a1", "position")
        assert wait(lambda: ctl.mode == pr.MODE_POSITION)
        log = hw.log
        t_on = max(i for i, e in enumerate(log) if e == ("torque", True))
        goals = [i for i, e in enumerate(log) if e[0] == "goal_pos"]
        last_goal_before = [i for i in goals if i < t_on][-1]
        assert abs(log[last_goal_before][1][0] - 1500) <= 2       # goal == present, not the stale 3000
        assert any(e == ("mode", pr.MODE_POSITION) for e in log)
    finally:
        ctl.stop()


def test_leaving_velocity_mode_writes_zero_velocity_first():
    _, hw, ctl = make(startup="velocity")
    ctl.start()
    try:
        ctl.submit_velocity([0.5, 0, 0, 0, 0, 0])
        assert wait(lambda: any(e[0] == "goal_vel" and e[1][0] > 0 for e in hw.log))
        n = len(hw.log)
        ctl.request_mode("a2", "position")
        assert wait(lambda: ctl.mode == pr.MODE_POSITION)
        seq = hw.log[n:]
        first_zero = next(i for i, e in enumerate(seq) if e[0] == "goal_vel" and not any(e[1]))
        first_off = next(i for i, e in enumerate(seq) if e == ("torque", False))
        assert first_zero < first_off
    finally:
        ctl.stop()


def test_velocity_scale_written_to_motor():
    _, hw, ctl = make(startup="velocity")
    ctl.start()
    try:
        ctl.submit_velocity([0, 0, 0, 0, 0.1, 0])      # wrist_roll, far from limits
        assert wait(lambda: any(e[0] == "goal_vel" and e[1][4] == 65 for e in hw.log))  # 0.1*651.9
    finally:
        ctl.stop()


def test_velocity_mode_stops_at_soft_limit_continuously():
    """One command, no refresh: the joint must still stop at the soft limit."""
    _, hw, ctl = make(startup="velocity")
    ctl.start()
    try:
        soft_max = ctl.limits[1].soft_max
        ctl.submit_velocity([0, 1.5, 0, 0, 0, 0])
        assert wait(lambda: ctl.snapshot()[3][1] > soft_max - 0.02, t=6)
        time.sleep(0.8)
        p = ctl.snapshot()[3][1]
        assert p <= soft_max + 1e-3
        assert p < ctl.limits[1].hard_max
        assert ctl.snapshot()[2] & 0b10                       # clamp flag for shoulder_lift
    finally:
        ctl.stop()


def test_position_commands_rules():
    _, hw, ctl = make()
    ctl.start()
    try:
        l = ctl.limits[0]
        ctl.submit_position([l.hard_max + 0.1, 0, 0, 0, 0, 0.5])      # beyond hard -> rejected
        time.sleep(0.1)
        assert not any(e[0] == "goal_pos" and e[1][0] > 3000 for e in hw.log)
        ctl.submit_position([l.soft_max + 0.02, 0, 0, 0, 0, 0.5])     # soft..hard -> clamped
        assert wait(lambda: hw.goal_pos[0] > 2047 + 300)
        want = ctl.models[0].rad_to_raw(l.soft_max)
        assert abs(hw.goal_pos[0] - want) <= 1
    finally:
        ctl.stop()


def test_commands_in_wrong_mode_ignored():
    _, hw, ctl = make()
    ctl.start()
    try:
        ctl.submit_velocity([1, 0, 0, 0, 0, 0])
        time.sleep(0.1)
        assert not any(e[0] == "goal_vel" and any(e[1]) for e in hw.log)
        assert any("ignored" in l for l in acks(ctl))
    finally:
        ctl.stop()


def test_overcurrent_limits_torque_then_reset():
    _, hw, ctl = make(startup="velocity", cur_escalate_after_s=30.0)
    ctl.start()
    try:
        ctl.submit_velocity([0, 0.2, 0, 0, 0, 0])
        hw.load_ma[1] = 5000.0                               # above the 2 A limit
        assert wait(lambda: ctl.snapshot()[1] == pr.FAULT_OVERCURRENT_LIMITED)
        tl = hw.torque_limit[1]
        assert hw.torque                                     # still holding, not limp
        assert hw.goal_vel == [0] * 6                        # motion stopped
        assert 300 <= hw.torque_limit[1] < 1000
        assert hw.torque_limit[0] == 1000                    # only the offender is limited
        ctl.submit_velocity([0, 1.0, 0, 0, 0, 0])            # ignored while faulted
        time.sleep(0.1)
        assert hw.goal_vel == [0] * 6
        hw.load_ma[1] = 100.0
        ctl.request_reset("r1")
        assert wait(lambda: ctl.snapshot()[1] == pr.FAULT_NONE)
        assert hw.torque_limit == [1000] * 6 and hw.torque
    finally:
        ctl.stop()


def test_overcurrent_escalates_to_torque_off():
    _, hw, ctl = make(startup="velocity")
    ctl.start()
    try:
        hw.load_ma[2] = 1e6                                  # no torque limit can fix this
        assert wait(lambda: ctl.snapshot()[1] == pr.FAULT_OVERCURRENT_TORQUE_OFF, t=3)
        assert hw.torque is False
    finally:
        ctl.stop()


def test_bus_failure_zeroes_velocity_and_faults():
    _, hw, ctl = make(startup="velocity", comm_error_limit=3)
    ctl.start()
    try:
        ctl.submit_velocity([0, 0, 0, 0, 0.3, 0])
        assert wait(lambda: any(e[0] == "goal_vel" and e[1][4] > 0 for e in hw.log))
        hw.fail_reads = 1000
        assert wait(lambda: ctl.snapshot()[1] == pr.FAULT_COMM_ERROR)
        assert hw.goal_vel == [0] * 6
    finally:
        hw.fail_reads = 0
        ctl.stop()


# ----------------------------------------------------------------- sockets
def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def start_server(startup="position"):
    cfg, hw, ctl = make(startup=startup)
    cfg["network"]["port"] = free_port()
    stop = threading.Event()
    srv = BridgeServer(cfg["network"], 100, ctl, stop)
    ctl.start()
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    time.sleep(0.2)
    return cfg, hw, ctl, srv, stop, th


class _Sock:
    """Socket whose close() really closes (makefile() keeps an fd alive otherwise)."""
    def __init__(self, s):
        self.s = s
        self.f = s.makefile("r")

    def sendall(self, b):
        self.s.sendall(b)

    def close(self):
        self.f.close()
        self.s.close()


def conn(port):
    c = _Sock(socket.create_connection(("127.0.0.1", port), timeout=2))
    return c, c.f


def read_until(f, tag, n=300):
    for _ in range(n):
        line = f.readline()
        if line.startswith(tag):
            return line.split()
    raise AssertionError(f"no {tag} line")


def test_tcp_mode_service_state_and_close():
    cfg, hw, ctl, srv, stop, th = start_server()
    port = cfg["network"]["port"]
    try:
        c, f = conn(port)
        assert read_until(f, "L2")
        s = read_until(f, "S2")
        assert int(s[2]) == pr.MODE_POSITION and len(s) == 5 + 12
        c.sendall(b"M2 42 velocity\n")
        a = read_until(f, "A2")
        assert a[1:3] == ["42", "ok"]
        c.sendall(b"V2 0 0 0 0 0 0.1 0\n")
        assert wait(lambda: any(e[0] == "goal_vel" and e[1][4] == 65 for e in hw.log))
        c.close()                                          # ROS node dies
        assert wait(lambda: hw.goal_vel == [0] * 6)        # arm is stopped
        c2, f2 = conn(port)                                # reconnect works at once
        assert read_until(f2, "S2")
        c2.close()
    finally:
        stop.set()
        th.join(3)
        ctl.stop()
    assert srv.listener is None
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", port))                            # port immediately reusable
    s.close()
    assert hw.closed


def test_newest_client_replaces_stale_one():
    cfg, hw, ctl, srv, stop, th = start_server(startup="velocity")
    port = cfg["network"]["port"]
    try:
        c1, f1 = conn(port)
        read_until(f1, "S2")
        c2, f2 = conn(port)                                # c1 is "hung", not closed
        assert read_until(f2, "S2")
        c2.sendall(b"V2 0 0 0 0 0 0.1 0\n")
        assert wait(lambda: any(e[0] == "goal_vel" and e[1][4] == 65 for e in hw.log))
        c1.close(); c2.close()
    finally:
        stop.set(); th.join(3); ctl.stop()


def test_single_instance_lock():
    port = free_port()
    a, b = SingleInstance(port), SingleInstance(port)
    a.acquire()
    with pytest.raises(RuntimeError, match="already running"):
        b.acquire()
    a.release()
    b.acquire()
    b.release()


def test_refuses_non_loopback():
    cfg, hw, ctl = make()
    cfg["network"]["host"] = "0.0.0.0"
    with pytest.raises(ValueError, match="loopback|127.0.0.1"):
        BridgeServer(cfg["network"], 50, ctl, threading.Event())
