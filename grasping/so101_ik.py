"""Exact inverse kinematics for the SO101's 5 arm joints, from the geometry in the URDF. Only needs numpy.

Why it is possible: shoulder_lift, elbow_flex and wrist_flex turn about parallel axes, so they move the hand inside one
vertical plane; shoulder_pan turns that plane, and wrist_roll spins the hand about an axis that lies in it.
What it costs: the hand can only point along directions inside that plane. A 6-DOF grasp usually points slightly out of
it. `project()` turns such a grasp by the smallest angle that puts it in the plane, about the point between the
fingertips, so the fingers still meet at the same place on the object.

All poses are T_base_gripperlink, metres. Joint order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def rot(axis, a):
    """Rotation matrices about x, y or z for an array of angles: (..., 3, 3)."""
    a = np.asarray(a, float); c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    r = {"x": [i, o, o, o, c, -s, o, s, c], "y": [c, o, s, o, i, o, -s, o, c], "z": [c, -s, o, s, c, o, o, o, i]}[axis]
    return np.stack(r, -1).reshape(a.shape + (3, 3))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class SO101:
    def __init__(self, urdf):
        joints = {j.get("name"): j for j in ET.parse(Path(urdf)).getroot().findall("joint")}
        self.origin, lim = [], []
        for n in JOINTS:
            o, l = joints[n].find("origin"), joints[n].find("limit")
            r, p, y = map(float, o.get("rpy").split())
            T = np.eye(4); T[:3, :3] = rot("z", y) @ rot("y", p) @ rot("x", r); T[:3, 3] = list(map(float, o.get("xyz").split()))
            self.origin.append(T); lim.append([float(l.get("lower")), float(l.get("upper"))])
        self.limits = np.array(lim)
        # Read the geometry off the zero pose: positions in the (forward, up) plane of the arm.
        T, frames = np.eye(4), []
        for O in self.origin:
            T = T @ O; frames.append(T.copy())
        pan, lift, elbow, wrist, hand = frames
        self.pan_xy = pan[:2, 3]; self.pan_sign = np.sign(pan[2, 2])
        self.signs = np.array([-np.sign(f[1, 2]) for f in (lift, elbow, wrist)])   # +: turns forward towards up
        rz = lambda p: np.array([p[0] - pan[0, 3], p[2]])
        self.shoulder = rz(lift[:3, 3]); u, f = rz(elbow[:3, 3]) - self.shoulder, rz(wrist[:3, 3]) - rz(elbow[:3, 3])
        self.L1, self.L2 = np.hypot(*u), np.hypot(*f)
        self.a1, self.a2 = np.arctan2(u[1], u[0]), np.arctan2(f[1], f[0])          # directions of both links at zero
        a = -hand[:3, 2]; self.a3 = np.arctan2(a[2], a[0])                         # direction of the hand at zero
        self.reach = float((hand[:3, 3] - wrist[:3, 3]) @ a)                       # wrist axis to gripper_link
        w = hand[:3, 3] - self.reach * a; self.side = w[1]                         # plane's sideways offset (0.2 mm)
        assert np.allclose([w[0], w[2]], wrist[[0, 2], 3], atol=1e-6), "the roll axis must cross the wrist axis"

    def fk(self, q):
        q = np.asarray(q, float); T = np.broadcast_to(np.eye(4), q.shape[:-1] + (4, 4))
        for i, O in enumerate(self.origin):
            J = np.zeros(q.shape[:-1] + (4, 4)); J[..., :3, :3] = rot("z", q[..., i]); J[..., 3, 3] = 1
            T = T @ O @ J
        return T

    def _pan(self, wrist):
        d = wrist[..., :2] - self.pan_xy; rho = np.hypot(d[..., 0], d[..., 1])
        return np.arctan2(d[..., 1], d[..., 0]) - np.arcsin(np.clip(self.side / np.maximum(rho, 1e-6), -1, 1))

    def _turned(self, R0, p_tcp, tcp, th):
        """The grasp turned by the smallest angle into the vertical plane at angle `th`. Returns the rotation, the turn, and by
        how much the arm would have to pan further to be in that plane (0 = consistent)."""
        a = -R0[..., 2]; n = np.stack([-np.sin(th), np.cos(th), 0 * th], -1)
        b = a - (a * n).sum(-1, keepdims=True) * n
        b = b / np.maximum(np.linalg.norm(b, axis=-1, keepdims=True), 1e-9)
        v, c = np.cross(a, b), (a * b).sum(-1)
        V = np.zeros(v.shape[:-1] + (3, 3))
        V[..., 0, 1], V[..., 0, 2], V[..., 1, 2] = -v[..., 2], v[..., 1], -v[..., 0]
        V[..., 1, 0], V[..., 2, 0], V[..., 2, 1] = v[..., 2], -v[..., 1], v[..., 0]
        R = (np.eye(3) + V + V @ V / np.maximum(1 + c, 1e-6)[..., None, None]) @ R0
        wrist = p_tcp - R @ tcp + self.reach * R[..., 2]
        return R, np.arccos(np.clip(c, -1, 1)), wrap(self._pan(wrist) - th)

    def project(self, T, tcp, steps=90):
        """Nearest pose the arm's plane allows, keeping `tcp` (a point in gripper_link) fixed. Returns pose, angle in rad.

        The plane's angle and the hand's pose depend on each other, so the angle is searched: try all, then refine every
        crossing by halving, and keep the one that turns the grasp least. Angle is inf where there is none."""
        T = np.asarray(T, float); shape = T.shape[:-2]; T = T.reshape(-1, 4, 4)
        R0, p = T[:, :3, :3], T[:, :3, :3] @ tcp + T[:, :3, 3]
        grid = np.linspace(*(self.limits[0] * 1.02), steps)
        R0g, pg = np.broadcast_to(R0[:, None], (len(T), steps, 3, 3)), np.broadcast_to(p[:, None], (len(T), steps, 3))
        miss = self._turned(R0g, pg, tcp, np.broadcast_to(grid, (len(T), steps)))[2]
        i, k = np.nonzero((miss[:, :-1] * miss[:, 1:] <= 0) & (abs(miss[:, :-1]) + abs(miss[:, 1:]) < 1.5))
        lo, hi, f = grid[k], grid[k + 1], miss[i, k]
        for _ in range(45):
            m = (lo + hi) / 2; fm = self._turned(R0[i], p[i], tcp, m)[2]; left = f * fm <= 0
            hi = np.where(left, m, hi); lo, f = np.where(left, lo, m), np.where(left, f, fm)
        R, turn, rest = self._turned(R0[i], p[i], tcp, (lo + hi) / 2)
        good = abs(rest) < 1e-6; i, R, turn = i[good], R[good], turn[good]
        out, angle = T.copy(), np.full(len(T), np.inf)
        for j in np.argsort(-turn):                                                # smallest turn is written last
            out[i[j], :3, :3] = R[j]; out[i[j], :3, 3] = p[i[j]] - R[j] @ tcp; angle[i[j]] = turn[j]
        return out.reshape(shape + (4, 4)), angle.reshape(shape)

    def ik(self, T):
        """Both elbow solutions for each pose: q (..., 2, 5), valid (..., 2). `T` must already lie in the arm's plane."""
        T = np.asarray(T, float); a = -T[..., :3, 2]; wrist = T[..., :3, 3] - self.reach * a
        th = self._pan(wrist); f = np.stack([np.cos(th), np.sin(th), 0 * th], -1)
        r = ((wrist[..., :2] - self.pan_xy) * f[..., :2]).sum(-1) - self.shoulder[0]; z = wrist[..., 2] - self.shoulder[1]
        d2 = r * r + z * z; c = (d2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
        bend = np.arccos(np.clip(c, -1, 1)); q, ok = [], []
        for s in (-1, 1):
            e = s * bend; t1 = np.arctan2(z, r) - np.arctan2(self.L2 * np.sin(e), self.L1 + self.L2 * np.cos(e))
            t3 = np.arctan2(a[..., 2], (a * f).sum(-1))
            j = np.stack([th * self.pan_sign, (t1 - self.a1) * self.signs[0], (e - (self.a2 - self.a1)) * self.signs[1],
                          (t3 - t1 - e - (self.a3 - self.a2)) * self.signs[2], 0 * th], -1)
            R0 = self.fk(j)[..., :3, :3]; M = np.swapaxes(R0, -1, -2) @ T[..., :3, :3]
            j[..., 4] = np.arctan2(M[..., 1, 0], M[..., 0, 0]); j = wrap(j)
            exact = abs(self.fk(j) - T).max((-1, -2)) < 1e-3                       # false if T is not in the arm's plane
            q.append(j); ok.append(exact & (abs(c) <= 1) & ((j >= self.limits[:, 0]) & (j <= self.limits[:, 1])).all(-1))
        return np.stack(q, -2), np.stack(ok, -1)


if __name__ == "__main__":     # self-test: python so101_ik.py path/to/so101.urdf
    import sys, time
    arm = SO101(sys.argv[1]); rng = np.random.default_rng(0)
    q = rng.uniform(arm.limits[:, 0], arm.limits[:, 1], (20000, 5)); T = arm.fk(q)
    d = (arm.fk(np.stack([q * 0, q], 1))[:, 1] - T); assert abs(d).max() < 1e-12
    front = np.einsum("ij,ij->i", (T[:, :2, 3] - arm.reach * -T[:, :2, 2]) - arm.pan_xy,
                      np.stack([np.cos(q[:, 0] * arm.pan_sign), np.sin(q[:, 0] * arm.pan_sign)], -1)) > 0.01
    t = time.time(); s, ok = arm.ik(T); dt = time.time() - t
    err = abs(arm.fk(s) - T[:, None]).max((-1, -2)); best = np.where(ok, err, 9).min(1)
    print(f"links {arm.L1:.4f} {arm.L2:.4f}, wrist to gripper_link {arm.reach:.4f}, side {arm.side*1e3:.2f} mm")
    print(f"{front.mean():.0%} of random poses have the wrist in front of the base; solved {np.mean(best[front] < 2e-4):.2%} of them "
          f"(the URDF rounds pi/2 to 1.5708, hence ~1e-5 m); {dt / len(T) * 1e6:.1f} us per pose")
    # Any 6-DOF grasp in front of the arm: after project() it must be exactly reachable, and the fingertip point must not move
    tcp = np.array([0.0207, 0.0, -0.0776]); n = 5000; G = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
    G[:, :3, :3] = np.linalg.qr(rng.normal(size=(n, 3, 3)))[0]; G[:, :3, :3] *= np.linalg.det(G[:, :3, :3])[:, None, None]
    r, th = rng.uniform(0.15, 0.32, n), rng.uniform(-1.2, 1.2, n)
    G[:, :3, 3] = np.stack([0.039 + r * np.cos(th), r * np.sin(th), rng.uniform(0.01, 0.12, n)], -1) - G[:, :3, :3] @ tcp
    t = time.time(); P, angle = arm.project(G, tcp); dt = time.time() - t; ok = np.isfinite(angle)
    q, valid = arm.ik(P); err = abs(arm.fk(q) - P[:, None]).max((-1, -2)).min(1)[ok]
    moved = np.linalg.norm((P[:, :3, :3] @ tcp + P[:, :3, 3]) - (G[:, :3, :3] @ tcp + G[:, :3, 3]), axis=1).max()
    print(f"project(): found for {ok.mean():.0%} of random grasps, {valid.any(1)[ok].mean():.0%} of those within reach and joint limits; "
          f"tip moved {moved:.0e} m; pose error after IK: median {np.median(err):.0e}, worst reachable {err[valid.any(1)[ok]].max():.0e}; {dt / n * 1e6:.0f} us per grasp")
