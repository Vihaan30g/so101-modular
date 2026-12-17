"""Unit conversion and per-joint limit construction (pure python, no hardware).

Arm joints (all but the gripper)
    rad = (raw - zero_raw) * 2*pi / 4096          true joint angle
    zero_raw is 2047 ("homing_pose": the pose LeRobot's calibration homes to) or
    the middle of the calibrated range ("range_mid").
Gripper
    The calibrated raw range [range_min, range_max] maps linearly onto the URDF
    gripper range [urdf_lo, urdf_hi] (closed .. open), as in the old servers.
Velocity
    Goal_Velocity unit is 1 step/s, 4096 steps/rev -> 1 rad/s = 4096/(2*pi) ~ 652.
"""

import math
from dataclasses import dataclass

from .protocol import JOINTS

STEPS_PER_REV = 4096
STEPS_PER_RAD = STEPS_PER_REV / (2.0 * math.pi)
RAD_PER_STEP = 1.0 / STEPS_PER_RAD

GRIPPER = "gripper"
GRIPPER_URDF_RAD = (-0.174533, 1.74533)


class ConfigError(Exception):
    pass


@dataclass(frozen=True)
class JointModel:
    name: str
    motor_id: int
    range_min: int
    range_max: int
    zero_raw: float
    is_gripper: bool
    urdf_lo: float
    urdf_hi: float

    @property
    def raw_per_rad(self):
        if self.is_gripper:
            return (self.range_max - self.range_min) / (self.urdf_hi - self.urdf_lo)
        return STEPS_PER_RAD

    def raw_to_rad(self, raw):
        if self.is_gripper:
            frac = (raw - self.range_min) / (self.range_max - self.range_min)
            return self.urdf_lo + frac * (self.urdf_hi - self.urdf_lo)
        return (raw - self.zero_raw) * RAD_PER_STEP

    def rad_to_raw(self, rad):
        if self.is_gripper:
            frac = (rad - self.urdf_lo) / (self.urdf_hi - self.urdf_lo)
            return self.range_min + frac * (self.range_max - self.range_min)
        return self.zero_raw + rad * STEPS_PER_RAD

    def vel_to_raw(self, rad_s):
        return rad_s * self.raw_per_rad


@dataclass(frozen=True)
class JointLimits:
    hard_min: float
    hard_max: float
    soft_min: float
    soft_max: float
    max_velocity: float      # rad/s
    current_limit_ma: float


def build_models(calibration, ctl, joint_cfg):
    """calibration: {joint: (id, drive_mode, range_min, range_max)}."""
    models = []
    for name in JOINTS:
        if name not in calibration:
            raise ConfigError(f"calibration is missing joint '{name}'")
        motor_id, drive_mode, rmin, rmax = calibration[name]
        if drive_mode != 0:
            raise ConfigError(
                f"{name}: drive_mode={drive_mode} is not supported (expected 0)")
        span = rmax - rmin
        if span < ctl["min_range_steps"]:
            raise ConfigError(
                f"{name}: calibrated range {rmin}..{rmax} is only {span} steps wide "
                f"(< min_range_steps={ctl['min_range_steps']}). The calibration of "
                f"this joint is invalid - redo it with lerobot-calibrate, moving "
                f"the joint through its whole range.")
        is_grip = name == GRIPPER
        if ctl["zero_reference"] == "range_mid":
            zero = (rmin + rmax) / 2.0
        elif ctl["zero_reference"] == "homing_pose":
            zero = float(ctl["homing_zero_raw"])
        else:
            raise ConfigError("zero_reference must be 'homing_pose' or 'range_mid'")
        jc = joint_cfg[name]
        if is_grip:
            lo, hi = GRIPPER_URDF_RAD
        else:
            lo, hi = jc["urdf_lower_rad"], jc["urdf_upper_rad"]
        models.append(JointModel(name, int(motor_id), int(rmin), int(rmax), zero, is_grip, lo, hi))
    return models


def build_limits(models, ctl, joint_cfg):
    limits = []
    for m in models:
        jc = joint_cfg[m.name]
        hmin, hmax = m.raw_to_rad(m.range_min), m.raw_to_rad(m.range_max)
        if ctl["clip_hard_to_urdf"] and not m.is_gripper:
            hmin, hmax = max(hmin, m.urdf_lo), min(hmax, m.urdf_hi)
        margin = math.radians(jc["soft_margin_deg"])
        smin = hmin + margin if jc.get("soft_min_deg") is None else math.radians(jc["soft_min_deg"])
        smax = hmax - margin if jc.get("soft_max_deg") is None else math.radians(jc["soft_max_deg"])
        if not (hmin <= smin < smax <= hmax):
            raise ConfigError(
                f"{m.name}: soft limits [{math.degrees(smin):.1f}, {math.degrees(smax):.1f}] deg "
                f"must satisfy hard_min <= soft_min < soft_max <= hard_max "
                f"(hard = [{math.degrees(hmin):.1f}, {math.degrees(hmax):.1f}] deg)")
        vmax = float(jc["max_velocity_rad_s"])
        cur = float(jc["current_limit_ma"])
        if vmax <= 0 or cur <= 0:
            raise ConfigError(f"{m.name}: max_velocity_rad_s and current_limit_ma must be > 0")
        limits.append(JointLimits(hmin, hmax, smin, smax, vmax, cur))
    return limits
