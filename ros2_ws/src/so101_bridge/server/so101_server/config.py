"""Server configuration: YAML file + environment overrides + validation."""

import copy
import os

import yaml

from .conversion import ConfigError
from .protocol import JOINTS

DEFAULTS = {
    "network": {"host": "127.0.0.1", "port": 50010, "allow_non_loopback": False},
    "robot": {
        "serial_port": "/dev/ttyACM0",
        "id": "calib2",
        "calibration_dir": "",
        "startup_mode": "position",
        "torque_off_on_exit": True,
    },
    "control": {
        "rate_hz": 50.0,
        "state_rate_hz": 50.0,
        "velocity_lookahead_s": 0.25,
        "max_raw_velocity": 3400,
        "position_speed_limit_rad_s": 0.0,
        "zero_reference": "homing_pose",
        "homing_zero_raw": 2047,
        "clip_hard_to_urdf": False,
        "min_range_steps": 200,
        "comm_error_limit": 5,
    },
    "current": {
        "enabled": True,
        "unit_ma": 6.5,
        "read_every_n": 1,
        "trip_time_s": 0.15,
        "escalate_after_s": 1.5,
        "limited_torque_fraction": 0.6,
        "min_torque_fraction": 0.3,
    },
}

JOINT_DEFAULTS = {
    "soft_margin_deg": 8.0,
    "soft_min_deg": None,
    "soft_max_deg": None,
    "max_velocity_rad_s": 3.0,
    "current_limit_ma": 2000.0,
}
URDF_LIMITS = {
    "shoulder_pan": (-1.91986, 1.91986),
    "shoulder_lift": (-1.74533, 1.74533),
    "elbow_flex": (-1.69, 1.544),
    "wrist_flex": (-1.65806, 1.65806),
    "wrist_roll": (-2.74385, 2.84121),
    "gripper": (-0.174533, 1.74533),
}

ENV_OVERRIDES = {
    "SO101_HOST": ("network", "host", str),
    "SO101_PORT": ("network", "port", int),
    "SO101_ROBOT_PORT": ("robot", "serial_port", str),
    "SO101_ROBOT_ID": ("robot", "id", str),
    "SO101_CALIBRATION_DIR": ("robot", "calibration_dir", str),
}


def _merge(base, over):
    for key, val in (over or {}).items():
        if isinstance(val, dict) and isinstance(base.get(key), dict):
            _merge(base[key], val)
        else:
            base[key] = val


def load_config(path):
    cfg = copy.deepcopy(DEFAULTS)
    raw = {}
    if path:
        with open(path, "r", encoding="utf-8") as fh:
            raw = yaml.safe_load(fh) or {}
    _merge(cfg, {k: v for k, v in raw.items() if k != "joints"})
    cfg["joints"] = {}
    for name in JOINTS:
        jc = dict(JOINT_DEFAULTS)
        jc["urdf_lower_rad"], jc["urdf_upper_rad"] = URDF_LIMITS[name]
        jc.update((raw.get("joints") or {}).get(name) or {})
        cfg["joints"][name] = jc
    unknown = set((raw.get("joints") or {})) - set(JOINTS)
    if unknown:
        raise ConfigError(f"unknown joint(s) in config: {sorted(unknown)}")

    for var, (sec, key, cast) in ENV_OVERRIDES.items():
        if os.environ.get(var):
            cfg[sec][key] = cast(os.environ[var])
    validate(cfg)
    return cfg


def validate(cfg):
    c, n, r = cfg["control"], cfg["network"], cfg["robot"]
    if r["startup_mode"] not in ("position", "velocity"):
        raise ConfigError("robot.startup_mode must be 'position' or 'velocity'")
    if not (1 <= n["port"] <= 65535):
        raise ConfigError("network.port out of range")
    if c["rate_hz"] <= 0 or c["state_rate_hz"] <= 0 or c["velocity_lookahead_s"] <= 0:
        raise ConfigError("control rates and velocity_lookahead_s must be > 0")
    if not (0 < c["max_raw_velocity"] <= 32767):
        raise ConfigError("control.max_raw_velocity must be in (0, 32767]")
    cur = cfg["current"]
    if not (0 < cur["min_torque_fraction"] <= cur["limited_torque_fraction"] <= 1):
        raise ConfigError("need 0 < current.min_torque_fraction <= limited_torque_fraction <= 1")
    if cur["read_every_n"] < 1:
        raise ConfigError("current.read_every_n must be >= 1")
