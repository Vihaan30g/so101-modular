"""Control core: owns the motor bus in a dedicated IO thread.

Threads
    net thread  (server.py)  parses ROS lines -> submit_*()/request_*() (short
                             lock), reads snapshot() and drains `outbox`.
    IO thread   (this file)  the ONLY code that touches the bus. Every cycle:
                             1 sync_read positions (+ currents), 2 safety checks,
                             3 sync_write goal. Mode switches and fault resets run
                             here too, between cycles.

Safety enforced here, for both modes (see safety.py for the rules):
    joint limits (soft/hard), per-joint current limits, bus-loss detection.
There is deliberately NO command-age watchdog: the last velocity stays active
until the higher level sends zero (joint limits still stop it).
"""

import logging
import queue
import threading
import time
import traceback

from . import protocol as pr
from .conversion import build_limits, build_models
from .hardware import HardwareError
from .safety import CurrentMonitor, beyond_hard, compute_torque_limit, limit_position, limit_velocity

log = logging.getLogger("so101.ctl")
N = pr.N


class Controller:
    def __init__(self, cfg, hw, calibration):
        self.cfg = cfg
        self.hw = hw
        c = cfg["control"]
        self.models = build_models(calibration, c, cfg["joints"])
        self.limits = build_limits(self.models, c, cfg["joints"])
        self.period = 1.0 / c["rate_hz"]
        self.lookahead = c["velocity_lookahead_s"]
        self.max_raw_vel = int(c["max_raw_velocity"])
        cur = cfg["current"]
        self.cur_enabled = cur["enabled"]
        self.cur_unit = cur["unit_ma"]
        self.cur_every = int(cur["read_every_n"])
        self.monitor = CurrentMonitor([l.current_limit_ma for l in self.limits], cur["trip_time_s"])

        self.outbox = queue.Queue(maxsize=256)
        self._lock = threading.Lock()
        self._requests = queue.Queue()
        self._stop = threading.Event()
        self._thread = None

        # shared state (guarded by _lock)
        self.mode = pr.MODE_POSITION
        self.fault = pr.FAULT_NONE
        self._cmd_pos = None
        self._cmd_seq = 0
        self._cmd_vel = [0.0] * N
        self._snap = (self.mode, self.fault, 0, [0.0] * N, [0.0] * N)
        self._throttle = {}

        # IO-thread-only state
        self._last_seq = 0
        self._last_pos_mask = 0
        self._tick_no = 0
        self._cur = [0.0] * N
        self._comm_fail = 0
        self._full_torque = [1000] * N
        self._torque_now = [1000] * N
        self._trip_t = 0.0
        self._offenders = []
        self._pos_speed_raw = self._position_speed_raw()

    # ------------------------------------------------------------------ API
    def limits_line(self):
        return pr.format_limits(
            [l.hard_min for l in self.limits], [l.hard_max for l in self.limits],
            [l.soft_min for l in self.limits], [l.soft_max for l in self.limits],
            [l.current_limit_ma for l in self.limits])

    def start(self):
        self._initialize()
        self._thread = threading.Thread(target=self._run, name="so101-io", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        self._safe_exit()

    def snapshot(self):
        with self._lock:
            return self._snap

    def submit_position(self, vec):
        with self._lock:
            if self.fault != pr.FAULT_NONE:
                reason = f"position command ignored: fault active ({pr.FAULT_TEXT[self.fault]})"
            elif self.mode != pr.MODE_POSITION:
                reason = "position command ignored: bridge is in velocity mode"
            else:
                self._cmd_pos = list(vec)
                self._cmd_seq += 1
                return
        self.event("warn", reason, key="rej_pos")

    def submit_velocity(self, vec):
        with self._lock:
            if self.fault != pr.FAULT_NONE:
                reason = f"velocity command ignored: fault active ({pr.FAULT_TEXT[self.fault]})"
            elif self.mode != pr.MODE_VELOCITY:
                reason = "velocity command ignored: bridge is in position mode"
            else:
                self._cmd_vel = list(vec)
                return
        self.event("warn", reason, key="rej_vel")

    def request_mode(self, req_id, name):
        self._requests.put(("mode", req_id, name))

    def request_reset(self, req_id):
        self._requests.put(("reset", req_id, None))

    def client_connected(self):
        with self._lock:
            self._cmd_vel = [0.0] * N

    def client_lost(self):
        """ROS side vanished: stop velocity motion (a position goal is simply held)."""
        with self._lock:
            self._cmd_vel = [0.0] * N

    def event(self, level, text, key=None, period=1.0):
        if key is not None:
            now = time.monotonic()
            with self._lock:
                if now - self._throttle.get(key, -1e9) < period:
                    return
                self._throttle[key] = now
        getattr(log, "error" if level == "error" else "warning" if level == "warn" else "info")(text)
        self._put(pr.format_event(level, text))

    def _put(self, line):
        try:
            self.outbox.put_nowait(line)
        except queue.Full:
            pass

    # ------------------------------------------------------------ lifecycle
    def _position_speed_raw(self):
        lim = float(self.cfg["control"]["position_speed_limit_rad_s"])
        if lim <= 0:
            return [0] * N
        return [max(1, min(self.max_raw_vel, int(round(m.vel_to_raw(lim))))) for m in self.models]

    def _initialize(self):
        hw = self.hw
        # Pin the goal to where the arm is BEFORE anything else, so a stale
        # Goal_Position register can never pull the arm somewhere.
        raw = hw.read_positions_raw()
        hw.write_goal_positions_raw(raw)
        full = hw.read_max_torque_limits() if hw.supports_torque_limit else None
        self._full_torque = list(full) if full else [1000] * N
        if hw.supports_torque_limit:
            hw.write_torque_limits(self._full_torque)   # undo a reduction left by a crashed run
        self._torque_now = list(self._full_torque)
        hw.write_goal_velocities_raw(self._pos_speed_raw)
        self.mode = pr.MODE_POSITION                    # SOFollower.connect leaves position mode
        if self.cfg["robot"]["startup_mode"] == "velocity":
            self._switch_mode(pr.MODE_VELOCITY)
        pos = [m.raw_to_rad(r) for m, r in zip(self.models, raw)]
        for p, lim, m in zip(pos, self.limits, self.models):
            if beyond_hard(p, lim, 0.02):
                log.warning("%s starts outside its hard limit", m.name)
        self._publish(0, pos, [0.0] * N)

    def _switch_mode(self, target, force=False):
        """Safe mode change (IO thread). Mirrors the hardware rules:
        zero the velocity, torque off, set mode, pin goal / zero velocity,
        restore full torque, torque on."""
        if target == self.mode and not force:
            return
        hw = self.hw
        with self._lock:
            self._cmd_vel = [0.0] * N
            self._cmd_pos = None
        hw.write_goal_velocities_raw([0] * N)
        hw.disable_torque()
        hw.set_operating_mode(target)
        if target == pr.MODE_POSITION:
            hw.write_goal_positions_raw(hw.read_positions_raw())   # BEFORE torque on
            hw.write_goal_velocities_raw(self._pos_speed_raw)      # speed cap (0 = max)
        else:
            hw.write_goal_velocities_raw([0] * N)
        if hw.supports_torque_limit:
            hw.write_torque_limits(self._full_torque)
            self._torque_now = list(self._full_torque)
        hw.enable_torque()
        with self._lock:
            self.mode = target
            self._last_seq = self._cmd_seq
            self._last_pos_mask = 0
        log.info("mode -> %s", pr.MODE_NAMES[target])

    def _safe_exit(self):
        try:
            self.hw.write_goal_velocities_raw(
                [0] * N if self.mode == pr.MODE_VELOCITY else self._pos_speed_raw)
        except Exception as exc:                               # noqa: BLE001
            log.error("zero velocity on exit failed: %s", exc)
        self.hw.close(torque_off=bool(self.cfg["robot"]["torque_off_on_exit"]))

    # ------------------------------------------------------------- IO thread
    def _run(self):
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self._process_requests()
                self._tick()
            except HardwareError as exc:
                self._comm_error(str(exc))
            except Exception:                                  # noqa: BLE001
                log.error("unexpected error in IO thread:\n%s", traceback.format_exc())
                self._fail(pr.FAULT_INTERNAL, "internal error (see server log)")
            next_t += self.period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()

    def _process_requests(self):
        while True:
            try:
                kind, req_id, arg = self._requests.get_nowait()
            except queue.Empty:
                return
            try:
                if kind == "mode":
                    self._handle_mode(req_id, arg)
                else:
                    self._handle_reset(req_id)
            except HardwareError as exc:
                self._put(pr.format_ack(req_id, False, f"hardware error: {exc}"))

    def _handle_mode(self, req_id, name):
        if name not in pr.MODE_BY_NAME:
            self._put(pr.format_ack(req_id, False, f"unknown mode '{name}' (use position|velocity)"))
        elif self.fault != pr.FAULT_NONE:
            self._put(pr.format_ack(req_id, False, "fault active: call reset_fault first"))
        else:
            self._switch_mode(pr.MODE_BY_NAME[name])
            self._put(pr.format_ack(req_id, True, f"mode is {name}"))

    def _handle_reset(self, req_id):
        if self.fault == pr.FAULT_NONE:
            self._put(pr.format_ack(req_id, True, "no fault active"))
            return
        self.monitor.reset()
        self._comm_fail = 0
        self._switch_mode(self.mode, force=True)   # restores torque limits, re-pins goal
        with self._lock:
            self.fault = pr.FAULT_NONE
        self.event("info", "fault cleared")
        self._put(pr.format_ack(req_id, True, "fault cleared"))

    def _tick(self):
        self._tick_no += 1
        raw = self.hw.read_positions_raw()
        if self.cur_enabled and self._tick_no % self.cur_every == 0:
            self._cur = self.hw.read_currents_ma(self.cur_unit)
        self._comm_fail = 0
        pos = [m.raw_to_rad(r) for m, r in zip(self.models, raw)]

        for p, lim, m in zip(pos, self.limits, self.models):
            if beyond_hard(p, lim, 0.03):
                self.event("warn", f"{m.name} is beyond its hard limit - only inward motion is allowed",
                           key="hard_" + m.name, period=2.0)

        mask = 0
        now = time.monotonic()
        if self.fault == pr.FAULT_NONE:
            if self.cur_enabled:
                bad = self.monitor.update(now, self._cur)
                if bad:
                    self._overcurrent(bad, raw)
            if self.fault == pr.FAULT_NONE:
                mask = (self._velocity_step(pos) if self.mode == pr.MODE_VELOCITY
                        else self._position_step())
        elif self.fault == pr.FAULT_OVERCURRENT_LIMITED:
            if now - self._trip_t >= self.cfg["current"]["escalate_after_s"] and any(
                    self._cur[i] > self.limits[i].current_limit_ma for i in self._offenders):
                self._torque_off()
                self._set_fault(pr.FAULT_OVERCURRENT_TORQUE_OFF)
                self.event("error", "current still above limit after torque limiting: torque disabled")
        self._publish(mask, pos, self._cur)

    def _velocity_step(self, pos):
        with self._lock:
            cmd = list(self._cmd_vel)
        out, mask = [], 0
        for i, (v, p) in enumerate(zip(cmd, pos)):
            v2, limited = limit_velocity(v, p, self.limits[i], self.lookahead)
            mask |= int(limited) << i
            r = int(round(self.models[i].vel_to_raw(v2)))
            out.append(max(-self.max_raw_vel, min(self.max_raw_vel, r)))
        self.hw.write_goal_velocities_raw(out)
        return mask

    def _position_step(self):
        with self._lock:
            tgt, seq = self._cmd_pos, self._cmd_seq
        if tgt is None or seq == self._last_seq:
            return self._last_pos_mask
        self._last_seq = seq
        raws, mask = [], 0
        for i, (t, lim, m) in enumerate(zip(tgt, self.limits, self.models)):
            v, limited = limit_position(t, lim)
            if v is None:
                self.event("warn",
                           f"position command rejected: {m.name} target {t:.3f} rad is outside the hard "
                           f"limit [{lim.hard_min:.3f}, {lim.hard_max:.3f}]", key="rej_hard", period=0.5)
                return self._last_pos_mask
            mask |= int(limited) << i
            r = int(round(m.rad_to_raw(v)))
            raws.append(max(m.range_min, min(m.range_max, r)))
        self.hw.write_goal_positions_raw(raws)
        self._last_pos_mask = mask
        return mask

    # ----------------------------------------------------------- fault paths
    def _overcurrent(self, bad, raw):
        names = ", ".join(f"{self.models[i].name} {self._cur[i]:.0f}>{self.limits[i].current_limit_ma:.0f} mA"
                          for i in bad)
        self._stop_motion(raw)
        self._offenders = list(bad)
        self._trip_t = time.monotonic()
        if self.hw.supports_torque_limit:
            cur = self.cfg["current"]
            new = list(self._torque_now)
            for i in bad:
                new[i] = compute_torque_limit(
                    new[i], self._cur[i], self.limits[i].current_limit_ma,
                    cur["limited_torque_fraction"], cur["min_torque_fraction"], self._full_torque[i])
            self.hw.write_torque_limits(new)
            self._torque_now = new
            self._set_fault(pr.FAULT_OVERCURRENT_LIMITED)
            pct = [round(n / f * 100) for n, f in zip(new, self._full_torque)]
            self.event("error", f"OVER-CURRENT {names}: motion stopped, torque limited to {pct} % "
                                f"(call reset_fault after the cause is removed)")
        else:
            self._torque_off()
            self._set_fault(pr.FAULT_OVERCURRENT_TORQUE_OFF)
            self.event("error", f"OVER-CURRENT {names}: torque disabled")

    def _stop_motion(self, raw):
        with self._lock:
            self._cmd_vel = [0.0] * N
            self._cmd_pos = None
        if self.mode == pr.MODE_VELOCITY:
            self.hw.write_goal_velocities_raw([0] * N)
        else:
            self.hw.write_goal_positions_raw(raw)

    def _torque_off(self):
        try:
            if self.mode == pr.MODE_VELOCITY:
                self.hw.write_goal_velocities_raw([0] * N)
        finally:
            self.hw.disable_torque()

    def _set_fault(self, code):
        with self._lock:
            self.fault = code
            m, _, mask, pos, cur = self._snap      # visible to ROS even if the next tick fails
            self._snap = (m, code, mask, pos, cur)

    def _fail(self, code, text):
        try:
            if self.mode == pr.MODE_VELOCITY:
                self.hw.write_goal_velocities_raw([0] * N)
        except Exception:                                      # noqa: BLE001
            pass
        self._set_fault(code)
        self.event("error", text)

    def _comm_error(self, text):
        self._comm_fail += 1
        with self._lock:
            self._cmd_vel = [0.0] * N
        if self.mode == pr.MODE_VELOCITY:
            try:
                self.hw.write_goal_velocities_raw([0] * N)
            except Exception:                                  # noqa: BLE001
                pass
        self.event("warn", f"bus error ({self._comm_fail}): {text}", key="comm", period=0.5)
        if self._comm_fail >= self.cfg["control"]["comm_error_limit"] and self.fault == pr.FAULT_NONE:
            self._set_fault(pr.FAULT_COMM_ERROR)
            self.event("error", "motor bus communication lost")

    def _publish(self, mask, pos, cur):
        with self._lock:
            self._snap = (self.mode, self.fault, mask, list(pos), list(cur))
