"""Motor-bus adapters. Only this module touches LeRobot / the serial port.

Hardware (the interface the controller relies on)
    connect() -> {joint: (id, drive_mode, range_min, range_max)}
    close(torque_off)
    read_positions_raw() / read_currents_ma()       one sync_read each
    write_goal_positions_raw(list[int])
    write_goal_velocities_raw(list[int])            steps/s, signed
    set_operating_mode(MODE_POSITION | MODE_VELOCITY)   (torque must be off)
    enable_torque() / disable_torque()
    read_torque_limits() / read_max_torque_limits() / write_torque_limits(list[int])
                                                    0..1000, or None
All methods raise HardwareError on bus problems.

The controller calls these from ONE thread only, so no bus lock is needed.
"""

import json
import logging
import os
import threading
import time

from .protocol import JOINTS, MODE_POSITION, MODE_VELOCITY

log = logging.getLogger("so101.hw")
FEETECH_MODE = {MODE_POSITION: 0, MODE_VELOCITY: 1}


class HardwareError(Exception):
    pass


def load_calibration_json(path):
    with open(os.path.expanduser(path), "r", encoding="utf-8") as fh:
        data = json.load(fh)
    return {
        j: (d["id"], d["drive_mode"], d["range_min"], d["range_max"])
        for j, d in data.items()
    }


class LeRobotHardware:
    supports_torque_limit = False

    def __init__(self, robot_cfg):
        self.cfg = robot_cfg
        self.robot = None
        self.bus = None
        self._joints = list(JOINTS)

    # ---- lifecycle -------------------------------------------------------
    def connect(self):
        # Imported lazily so the rest of the server (and its tests) work
        # without LeRobot installed.
        from pathlib import Path

        from lerobot.robots.so_follower.config_so_follower import SOFollowerRobotConfig
        from lerobot.robots.so_follower.so_follower import SOFollower

        kwargs = {}
        if self.cfg.get("calibration_dir"):
            cal_dir = Path(os.path.expanduser(self.cfg["calibration_dir"]))
            cal_file = cal_dir / f"{self.cfg['id']}.json"
            if not cal_file.is_file():
                raise HardwareError(f"calibration file not found: {cal_file}")
            kwargs["calibration_dir"] = cal_dir
        else:
            default = Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower" / f"{self.cfg['id']}.json"
            if not default.is_file():
                log.warning("default LeRobot calibration file %s not found "
                            "(set robot.calibration_dir if it lives elsewhere)", default)

        config = SOFollowerRobotConfig(port=self.cfg["serial_port"], id=self.cfg["id"], **kwargs)
        self.robot = SOFollower(config)
        try:
            self.robot.connect(calibrate=False)
        except Exception as exc:
            self.robot = None
            raise HardwareError(f"cannot connect to motor bus: {exc}") from exc
        self.bus = self.robot.bus
        missing = [j for j in JOINTS if j not in self.bus.calibration]
        if missing:
            self.close(torque_off=True)
            raise HardwareError("LeRobot calibration is missing: " + ", ".join(missing))

        # Probe the registers we depend on: fail closed rather than run blind.
        try:
            self.bus.sync_read("Present_Current", self._joints, normalize=False)
        except Exception as exc:
            self.close(torque_off=True)
            raise HardwareError(
                "cannot read 'Present_Current' - this LeRobot version does not expose it, "
                f"so over-current protection is impossible: {exc}") from exc
        try:
            self.bus.sync_read("Torque_Limit", self._joints, normalize=False)
            self.supports_torque_limit = True
        except Exception as exc:
            log.warning("Torque_Limit register unavailable (%s): over-current "
                        "protection will switch torque off instead of limiting it", exc)

        cal = self.bus.calibration
        return {j: (cal[j].id, cal[j].drive_mode, cal[j].range_min, cal[j].range_max) for j in JOINTS}

    def close(self, torque_off=True):
        robot, self.robot, self.bus = self.robot, None, None
        if robot is None:
            return
        try:
            if torque_off:
                robot.bus.disable_torque(self._joints)
        except Exception as exc:
            log.error("torque disable on close failed: %s", exc)
        try:
            robot.disconnect()
        except Exception as exc:
            log.error("robot.disconnect failed: %s", exc)

    # ---- helpers ---------------------------------------------------------
    def _call(self, what, fn, *a, **kw):
        try:
            return fn(*a, **kw)
        except Exception as exc:
            raise HardwareError(f"{what}: {exc}") from exc

    def _read(self, reg):
        d = self._call(f"read {reg}", self.bus.sync_read, reg, self._joints, normalize=False)
        return [d[j] for j in JOINTS]

    def _write(self, reg, values):
        self._call(f"write {reg}", self.bus.sync_write, reg,
                   {j: int(v) for j, v in zip(JOINTS, values)}, normalize=False)

    # ---- interface -------------------------------------------------------
    def read_positions_raw(self):
        return self._read("Present_Position")

    def read_currents_ma(self, unit_ma=6.5):
        currents = []
        for raw in self._read("Present_Current"):
            # STS3215 current is sign-magnitude with bit 15 as the sign.
            if raw & 0x8000:
                raw = raw & 0x7FFF
            elif raw > 0x7FFF:
                raw = 0
            currents.append(abs(raw) * unit_ma)
        return currents

    def write_goal_positions_raw(self, raw):
        self._write("Goal_Position", raw)

    def write_goal_velocities_raw(self, raw):
        self._write("Goal_Velocity", raw)

    def set_operating_mode(self, mode):
        for j in JOINTS:
            self._call("write Operating_Mode", self.bus.write, "Operating_Mode", j, FEETECH_MODE[mode])

    def enable_torque(self):
        self._call("enable torque", self.bus.enable_torque, self._joints)

    def disable_torque(self):
        self._call("disable torque", self.bus.disable_torque, self._joints)

    def read_torque_limits(self):
        return self._read("Torque_Limit") if self.supports_torque_limit else None

    def read_max_torque_limits(self):
        """Full-scale Torque_Limit per joint (EEPROM Max_Torque_Limit)."""
        try:
            return self._read("Max_Torque_Limit")
        except HardwareError:
            return [1000] * len(JOINTS)

    def write_torque_limits(self, values):
        self._write("Torque_Limit", values)


class FakeHardware:
    """Simulated servo bus (--simulate and tests). Same interface as above."""

    supports_torque_limit = True

    def __init__(self, calibration, speed_steps_s=1500.0):
        self.calibration = calibration
        self.speed = speed_steps_s
        self.pos = [float(2047)] * len(JOINTS)
        self.mode = MODE_POSITION
        self.torque = True
        self.goal_pos = list(self.pos)
        self.goal_vel = [0] * len(JOINTS)
        self.torque_limit = [1000] * len(JOINTS)
        self.load_ma = [60.0] * len(JOINTS)     # tests/sim can raise this
        self.fail_reads = 0                     # tests: raise on next N reads
        self.closed = False
        self.log = []                           # (what, value) for assertions
        self._t = time.monotonic()
        self._lock = threading.Lock()

    def connect(self):
        return dict(self.calibration)

    def close(self, torque_off=True):
        self.closed = True
        if torque_off:
            self.torque = False

    def _advance(self):
        now = time.monotonic()
        dt, self._t = now - self._t, now
        if not self.torque:
            return
        for i in range(len(self.pos)):
            lo, hi = 0.0, 4095.0
            if self.mode == MODE_VELOCITY:
                self.pos[i] += self.goal_vel[i] * dt
            else:
                speed = abs(self.goal_vel[i]) or self.speed
                err = self.goal_pos[i] - self.pos[i]
                step = max(-speed * dt, min(speed * dt, err))
                self.pos[i] += step
            self.pos[i] = max(lo, min(hi, self.pos[i]))

    def _maybe_fail(self):
        if self.fail_reads > 0:
            self.fail_reads -= 1
            raise HardwareError("simulated read failure")

    def read_positions_raw(self):
        with self._lock:
            self._maybe_fail()
            self._advance()
            return [int(round(p)) for p in self.pos]

    def read_currents_ma(self, unit_ma=6.5):
        with self._lock:
            self._maybe_fail()
            return [l * (tl / 1000.0) if self.torque else 0.0
                    for l, tl in zip(self.load_ma, self.torque_limit)]

    def write_goal_positions_raw(self, raw):
        with self._lock:
            self.goal_pos = [float(v) for v in raw]
            self.log.append(("goal_pos", list(raw)))

    def write_goal_velocities_raw(self, raw):
        with self._lock:
            self._advance()
            self.goal_vel = [int(v) for v in raw]
            self.log.append(("goal_vel", list(raw)))

    def set_operating_mode(self, mode):
        with self._lock:
            if self.torque:
                raise HardwareError("operating mode written with torque enabled")
            self.mode = mode
            self.log.append(("mode", mode))

    def enable_torque(self):
        with self._lock:
            self._advance()
            self.torque = True
            self.log.append(("torque", True))

    def disable_torque(self):
        with self._lock:
            self._advance()
            self.torque = False
            self.log.append(("torque", False))

    def read_torque_limits(self):
        return list(self.torque_limit)

    def read_max_torque_limits(self):
        return [1000] * len(JOINTS)

    def write_torque_limits(self, values):
        with self._lock:
            self.torque_limit = [int(v) for v in values]
            self.log.append(("torque_limit", list(values)))
