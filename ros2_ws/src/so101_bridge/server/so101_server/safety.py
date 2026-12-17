"""Central safety rules (pure functions / small classes, no hardware).

Limit semantics: the SOFT limit is the operating limit, the HARD limit (from the
LeRobot calibration) is the absolute backstop.

position target  beyond hard -> whole command rejected
                 beyond soft -> clamped onto the soft limit
velocity target  every control cycle the joint's predicted position
                 p + v*lookahead is compared with the soft limit and v is
                 reduced so the joint lands on (never past) the soft limit.
                 Outward motion is blocked at/beyond the limit, inward allowed.
"""

from .conversion import JointLimits


def limit_velocity(v, p, lim: JointLimits, lookahead_s):
    """Return (v_out, limited). v, p in rad/s, rad."""
    limited = False
    if v > lim.max_velocity:
        v, limited = lim.max_velocity, True
    elif v < -lim.max_velocity:
        v, limited = -lim.max_velocity, True

    if v > 0:
        if p >= lim.soft_max:
            return 0.0, True
        if p + v * lookahead_s > lim.soft_max:
            return (lim.soft_max - p) / lookahead_s, True
    elif v < 0:
        if p <= lim.soft_min:
            return 0.0, True
        if p + v * lookahead_s < lim.soft_min:
            return (lim.soft_min - p) / lookahead_s, True
    return v, limited


def limit_position(target, lim: JointLimits):
    """Return (value, limited). value is None if beyond the hard limit."""
    if target < lim.hard_min or target > lim.hard_max:
        return None, True
    if target > lim.soft_max:
        return lim.soft_max, True
    if target < lim.soft_min:
        return lim.soft_min, True
    return target, False


def beyond_hard(p, lim: JointLimits, tol=0.0):
    return p < lim.hard_min - tol or p > lim.hard_max + tol


class CurrentMonitor:
    """Reports joints whose current stayed above their threshold for trip_time_s."""

    def __init__(self, limits_ma, trip_time_s):
        self.limits = list(limits_ma)
        self.trip_time = trip_time_s
        self._since = [None] * len(self.limits)

    def reset(self):
        self._since = [None] * len(self.limits)

    def update(self, now, currents_ma):
        tripped = []
        for i, (cur, lim) in enumerate(zip(currents_ma, self.limits)):
            if cur > lim:
                if self._since[i] is None:
                    self._since[i] = now
                if now - self._since[i] >= self.trip_time:
                    tripped.append(i)
            else:
                self._since[i] = None
        return tripped


def compute_torque_limit(current_reg, measured_ma, threshold_ma,
                         target_fraction, min_fraction, full_scale=1000):
    """Torque_Limit register value expected to bring the current to
    target_fraction * threshold (current ~ proportional to torque when the
    motor is saturated), never below min_fraction of full scale."""
    if measured_ma <= 0:
        return int(current_reg)
    new = current_reg * (threshold_ma * target_fraction) / measured_ma
    new = max(new, min_fraction * full_scale)
    return int(min(new, current_reg))
