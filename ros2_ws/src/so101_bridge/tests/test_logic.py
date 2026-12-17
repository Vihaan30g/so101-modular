import math

import pytest

from so101_server import protocol as pr
from so101_server.config import load_config
from so101_server.conversion import (STEPS_PER_RAD, ConfigError, JointLimits,
                                     build_limits, build_models)
from so101_server.hardware import LeRobotHardware, load_calibration_json
from so101_server.safety import (CurrentMonitor, compute_torque_limit,
                                 limit_position, limit_velocity)
import os

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = os.path.join(PKG, "config", "server.yaml")
CAL = os.path.join(PKG, "config", "sim_calibration.json")


def models_limits(cal=None, cfg=None):
    cfg = cfg or load_config(CFG)
    cal = cal or load_calibration_json(CAL)
    m = build_models(cal, cfg["control"], cfg["joints"])
    return m, build_limits(m, cfg["control"], cfg["joints"]), cfg


def test_velocity_scale_is_4096_over_2pi():
    m, _, _ = models_limits()
    assert STEPS_PER_RAD == pytest.approx(651.898, abs=1e-3)
    assert m[0].vel_to_raw(1.0) == pytest.approx(651.9, abs=0.1)


def test_arm_roundtrip_and_zero():
    m, _, _ = models_limits()
    for joint in m[:5]:
        assert joint.raw_to_rad(2047) == pytest.approx(0.0)
        assert joint.raw_to_rad(joint.rad_to_raw(0.7)) == pytest.approx(0.7)
    assert m[0].raw_to_rad(2047 + 1024) == pytest.approx(math.pi / 2, abs=1e-3)


def test_gripper_maps_range_to_urdf():
    m, _, _ = models_limits()
    g = m[5]
    assert g.raw_to_rad(g.range_min) == pytest.approx(-0.174533)
    assert g.raw_to_rad(g.range_max) == pytest.approx(1.74533)


def test_hard_from_calibration_soft_inside():
    m, lim, _ = models_limits()
    for mm, l in zip(m, lim):
        assert l.hard_min == pytest.approx(mm.raw_to_rad(mm.range_min))
        assert l.hard_min < l.soft_min < l.soft_max < l.hard_max


def test_explicit_soft_limits_override_margin():
    cfg = load_config(CFG)
    cfg["joints"]["shoulder_pan"]["soft_min_deg"] = -50
    cfg["joints"]["shoulder_pan"]["soft_max_deg"] = 60
    _, lim, _ = models_limits(cfg=cfg)
    assert lim[0].soft_min == pytest.approx(math.radians(-50))
    assert lim[0].soft_max == pytest.approx(math.radians(60))


def test_soft_outside_hard_rejected():
    cfg = load_config(CFG)
    cfg["joints"]["shoulder_pan"]["soft_max_deg"] = 170
    with pytest.raises(ConfigError):
        models_limits(cfg=cfg)


def test_bad_gripper_calibration_rejected():
    cal = load_calibration_json(CAL)
    cal["gripper"] = (6, 0, 2040, 2047)          # your calib1.json
    with pytest.raises(ConfigError, match="gripper"):
        models_limits(cal=cal)


L = JointLimits(-2.0, 2.0, -1.5, 1.5, 3.0, 1000)


def test_velocity_free_inside():
    assert limit_velocity(0.5, 0.0, L, 0.25) == (0.5, False)


def test_velocity_clamped_to_land_on_soft():
    v, lim = limit_velocity(2.0, 1.2, L, 0.25)      # would reach 1.7 > 1.5
    assert lim and v == pytest.approx((1.5 - 1.2) / 0.25)
    assert 1.2 + v * 0.25 <= 1.5 + 1e-9


def test_velocity_blocked_at_and_beyond_soft_but_inward_allowed():
    assert limit_velocity(1.0, 1.5, L, 0.25) == (0.0, True)
    assert limit_velocity(1.0, 1.8, L, 0.25) == (0.0, True)     # between soft and hard
    v, _ = limit_velocity(-1.0, 1.8, L, 0.25)
    assert v == -1.0                                           # moving back in is allowed
    assert limit_velocity(-1.0, -1.5, L, 0.25) == (0.0, True)


def test_velocity_max_clamp():
    v, lim = limit_velocity(10.0, 0.0, L, 0.1)
    assert lim and v == 3.0


def test_position_rules():
    assert limit_position(2.5, L) == (None, True)               # beyond hard: reject
    assert limit_position(1.8, L) == (1.5, True)                # soft..hard: clamp
    assert limit_position(-1.8, L) == (-1.5, True)
    assert limit_position(0.3, L) == (0.3, False)


def test_current_monitor_debounce():
    m = CurrentMonitor([1000, 1000], 0.15)
    assert m.update(0.0, [1500, 10]) == []
    assert m.update(0.1, [1500, 10]) == []
    assert m.update(0.2, [1500, 10]) == [0]
    m.update(0.3, [10, 10])
    assert m.update(0.4, [1500, 10]) == []                      # timer restarted


def test_torque_limit_calculation():
    # 2000 mA measured vs 1000 limit, aim 60% -> torque 1000 * 600/2000 = 300
    assert compute_torque_limit(1000, 2000, 1000, 0.6, 0.3) == 300
    assert compute_torque_limit(1000, 6000, 1000, 0.6, 0.3) == 300   # floor 30 %
    assert compute_torque_limit(500, 400, 1000, 0.6, 0.3, 500) == 500   # never raises the limit


def test_protocol_roundtrip():
    k, v = pr.parse_command("V2 1.0 0 0 0 0 0 0.5")
    assert k == "V" and v[-1] == 0.5
    assert pr.parse_command("P2 1 1 2 3")[0] is None
    assert pr.parse_command("V2 1 nan 0 0 0 0 0")[0] is None
    assert pr.parse_command("M2 7 velocity") == ("M", ("7", "velocity"))


class _LeRobotSignatureBus:
    def __init__(self):
        self.values = {"Present_Current": [100, 0x8001, 300, 400, 500, 600]}

    def sync_read(self, data_name, motors=None, *, normalize=True, num_retry=0):
        return {motor: value for motor, value in zip(pr.JOINTS, self.values[data_name])}

    def sync_write(self, data_name, values, *, normalize=True, num_retry=0):
        return None

    def write(self, data_name, motor, value, *, normalize=True, num_retry=0):
        return None

    def enable_torque(self, motors=None, num_retry=0):
        return None

    def disable_torque(self, motors=None, num_retry=0):
        return None

    def disconnect(self, disable_torque=True):
        return None


def test_lerobot_adapter_handles_sts3215_current_sign_and_method_signatures():
    hw = LeRobotHardware({"serial_port": "/dev/ttyFAKE", "id": "calib2"})
    hw.bus = _LeRobotSignatureBus()
    hw.supports_torque_limit = True
    currents = hw.read_currents_ma()
    assert currents[0] == pytest.approx(650.0)
    assert currents[1] == pytest.approx(6.5)       # sign bit + magnitude 1
    assert currents[-1] == pytest.approx(3900.0)
