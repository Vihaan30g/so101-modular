"""Entry point: python -m so101_server [--config FILE] [--simulate]"""

import argparse
import atexit
import logging
import math
import os
import signal
import sys
import threading

from .config import load_config
from .controller import Controller
from .conversion import ConfigError
from .hardware import FakeHardware, HardwareError, LeRobotHardware, load_calibration_json
from .server import BridgeServer, SingleInstance

log = logging.getLogger("so101")


def default_config_path():
    here = os.path.dirname(os.path.realpath(__file__))
    up = lambda p, n: p if n == 0 else up(os.path.dirname(p), n - 1)   # noqa: E731
    candidates = [
        os.path.join(up(here, 2), "config", "server.yaml"),            # source: <pkg>/server/so101_server
        os.path.join(up(here, 4), "share", "so101_bridge", "config", "server.yaml"),  # install space
    ]
    return next((c for c in candidates if os.path.isfile(c)), candidates[0])


def main(argv=None):
    ap = argparse.ArgumentParser(description="SO-101 LeRobot hardware server")
    ap.add_argument("--config", default=None, help="server.yaml (default: package config)")
    ap.add_argument("--simulate", action="store_true", help="simulated servos, no hardware/LeRobot")
    ap.add_argument("--sim-calibration", default=None, help="LeRobot calibration json used by --simulate")
    ap.add_argument("--log-level", default="INFO")
    args = ap.parse_args(argv)
    logging.basicConfig(level=args.log_level.upper(),
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")

    cfg_path = args.config or default_config_path()
    stop = threading.Event()
    lock = hw = ctl = None
    try:
        cfg = load_config(cfg_path)
        log.info("config: %s", cfg_path)
        lock = SingleInstance(cfg["network"]["port"])
        lock.acquire()

        if args.simulate:
            cal_path = args.sim_calibration or os.path.join(os.path.dirname(cfg_path), "sim_calibration.json")
            hw = FakeHardware(load_calibration_json(cal_path))
            log.warning("SIMULATION: no hardware is used (calibration %s)", cal_path)
        else:
            hw = LeRobotHardware(cfg["robot"])
        calibration = hw.connect()

        ctl = Controller(cfg, hw, calibration)
        for m, l in zip(ctl.models, ctl.limits):
            log.info("%-14s raw %4d..%4d  hard [%7.1f,%7.1f] deg  soft [%7.1f,%7.1f] deg  I<=%4.0f mA",
                     m.name, m.range_min, m.range_max, math.degrees(l.hard_min), math.degrees(l.hard_max),
                     math.degrees(l.soft_min), math.degrees(l.soft_max), l.current_limit_ma)
        server = BridgeServer(cfg["network"], cfg["control"]["state_rate_hz"], ctl, stop)

        def on_signal(signum, _frame):
            log.info("signal %s received: shutting down", signal.Signals(signum).name)
            stop.set()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, on_signal)
        atexit.register(lambda: lock.release())

        ctl.start()
        server.serve_forever()
        return 0
    except (ConfigError, HardwareError, RuntimeError, ValueError, FileNotFoundError, OSError) as exc:
        log.error("%s", exc)
        return 2
    finally:
        stop.set()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)   # a repeated Ctrl-C must not interrupt cleanup
        try:
            if ctl is not None and ctl._thread is not None:
                ctl.stop()                       # stops IO thread, zero velocity, closes bus
            elif hw is not None:
                hw.close(torque_off=True)
        except Exception as exc:                 # noqa: BLE001
            log.error("cleanup error: %s", exc)
        if lock is not None:
            lock.release()
        log.info("server exited cleanly")


if __name__ == "__main__":
    sys.exit(main())
