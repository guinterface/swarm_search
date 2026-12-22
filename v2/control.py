"""Cascaded quadrotor controller (written for this project) and a path follower.

Outer loop: position and velocity PD with feed-forward, gives a desired force vector.
Inner loop: geometric attitude control on SO(3) (Lee, Leok and McClamroch, CDC 2010), gives body moments.
All drones are handled at once with numpy arrays of shape (N, ...).
"""
import numpy as np
from world import MASS, J, THRUST_MAX, GEAR_M

G = 9.81


def quat_to_R(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - z * w); R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w); R[:, 2, 1] = 2 * (y * z + x * w); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


class Controller:
    def __init__(self, n, kp=6.0, kd=4.5, a_xy_max=3.0, att_bw=25.0, att_zeta=0.9, moment_ctrl_max=1.0):
        self.n, self.kp, self.kd, self.a_xy_max = n, kp, kd, a_xy_max
        self.kR = J * att_bw ** 2
        self.kW = J * 2 * att_zeta * att_bw
        self.mmax = moment_ctrl_max

    def __call__(self, p, v, q, w, p_ref, v_ref, yaw_ref):
        """p, v world (N,3); q (N,4) wxyz; w body rates (N,3). Returns ctrl (N,4) = thrust, mx, my, mz."""
        a = self.kp * (p_ref - p) + self.kd * (v_ref - v)
        axy = np.linalg.norm(a[:, :2], axis=1, keepdims=True)
        a[:, :2] *= np.minimum(1.0, self.a_xy_max / np.maximum(axy, 1e-9))
        a[:, 2] = np.clip(a[:, 2], -4.0, 4.0)
        f = MASS * (a + np.array([0, 0, G]))
        R = quat_to_R(q)
        T = np.einsum('ni,ni->n', f, R[:, :, 2])
        b3 = f / np.linalg.norm(f, axis=1, keepdims=True)
        b1c = np.stack([np.cos(yaw_ref), np.sin(yaw_ref), np.zeros(self.n)], 1)
        b2 = np.cross(b3, b1c); b2 /= np.linalg.norm(b2, axis=1, keepdims=True)
        b1 = np.cross(b2, b3)
        Rd = np.stack([b1, b2, b3], 2)
        E = np.einsum('nji,njk->nik', Rd, R) - np.einsum('nji,njk->nik', R, Rd)
        eR = 0.5 * np.stack([E[:, 2, 1], E[:, 0, 2], E[:, 1, 0]], 1)
        M = -self.kR * eR - self.kW * w + np.cross(w, J * w)
        ctrl = np.empty((self.n, 4))
        ctrl[:, 0] = np.clip(T, 0, THRUST_MAX)
        ctrl[:, 1:] = np.clip(-M / GEAR_M, -self.mmax, self.mmax)  # menagerie gear is negative
        return ctrl


class PathFollower:
    """A reference point slides along a polyline (metres, xy) at a speed that slows before corners,
    and waits when the drone falls more than `lag` behind."""

    def __init__(self, pts, v_max=1.0, a_max=1.5, v_corner=0.25, lag=0.15):
        self.pts = np.asarray(pts, float)
        self.k, self.s = 0, 0.0   # segment index, distance along it
        self.v_max, self.a_max, self.v_corner, self.lag = v_max, a_max, v_corner, lag
        self.speed = 0.0

    def done(self):
        return self.k >= len(self.pts) - 1

    def ref(self):
        if self.done():
            return self.pts[-1], np.zeros(2)
        a, b = self.pts[self.k], self.pts[self.k + 1]
        L = np.linalg.norm(b - a); d = (b - a) / max(L, 1e-9)
        return a + d * self.s, d * self.speed

    def step(self, dt, pos_xy):
        if self.done():
            self.speed = 0.0; return
        r, _ = self.ref()
        a, b = self.pts[self.k], self.pts[self.k + 1]
        L = np.linalg.norm(b - a)
        left = L - self.s
        last = self.k + 2 >= len(self.pts)
        v_end = 0.0 if last else self.v_corner
        target = min(self.v_max, np.sqrt(v_end ** 2 + 2 * self.a_max * max(left, 0)))
        if np.linalg.norm(r - pos_xy) > self.lag:
            target = 0.0
        self.speed = min(target, self.speed + self.a_max * dt) if target > self.speed else target
        self.s += self.speed * dt
        while not self.done() and self.s >= np.linalg.norm(self.pts[self.k + 1] - self.pts[self.k]):
            self.s -= np.linalg.norm(self.pts[self.k + 1] - self.pts[self.k]); self.k += 1
        if self.done():
            self.s = 0.0


def simplify(cells):
    """Drop collinear cells from a 4-connected grid path."""
    out = [cells[0]]
    for i in range(1, len(cells) - 1):
        a, b, c = out[-1], cells[i], cells[i + 1]
        if (b[0] - a[0]) * (c[1] - b[1]) != (b[1] - a[1]) * (c[0] - b[0]):
            out.append(b)
    if len(cells) > 1:
        out.append(cells[-1])
    return out
