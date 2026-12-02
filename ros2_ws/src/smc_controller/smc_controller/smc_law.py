"""Kinematic sliding mode controller for a holonomic (mecanum) base.

Plant (world frame):   p_dot = R(theta) @ u,   p = [x, y, theta],  u = [vx, vy, wz] (body)
Tracking error:        e = p - p_d             (theta error wrapped to [-pi, pi])
Sliding surface:       s = e + lam * integral(e) dt
Reaching law:          s_dot = -k * sat(s / phi) - eta * s
Control:               u = R(theta)^T @ (p_d_dot - lam * e - k * sat(s / phi) - eta * s)

Lyapunov V = 0.5 s^2 -> V_dot <= -(k - d_max)|s| when |disturbance| < k, so s -> 0 in
finite time, then e -> 0 exponentially (rate lam). sat() with boundary layer phi kills chattering.
"""
import numpy as np


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def rot(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def sat(x):
    return np.clip(x, -1.0, 1.0)


class SMC:
    def __init__(self, lam, k, eta, phi, u_max, int_limit):
        self.lam = np.asarray(lam, float)        # surface slope per axis [x, y, th]
        self.k = np.asarray(k, float)            # switching gain (> disturbance bound)
        self.eta = np.asarray(eta, float)        # proportional reaching term
        self.phi = np.asarray(phi, float)        # boundary layer thickness
        self.u_max = np.asarray(u_max, float)    # [vx, vy, wz] limits
        self.int_limit = np.asarray(int_limit, float)
        self.reset()

    def reset(self):
        self.ie = np.zeros(3)

    def step(self, p, p_d, p_d_dot, dt):
        e = np.asarray(p, float) - np.asarray(p_d, float)
        e[2] = wrap(e[2])
        ie_new = np.clip(self.ie + e * dt, -self.int_limit, self.int_limit)
        s = e + self.lam * ie_new
        v_world = np.asarray(p_d_dot, float) - self.lam * e - self.k * sat(s / self.phi) - self.eta * s
        u_raw = rot(p[2]).T @ v_world
        u = np.clip(u_raw, -self.u_max, self.u_max)
        if not np.any(np.abs(u_raw[:2]) > self.u_max[:2]):   # conditional integration (anti-windup)
            self.ie = ie_new
        return u, e, s


class PIBaseline:
    """Baseline for comparison: feedforward + PI on world-frame error (no switching term).
    u = R^T (p_d_dot - kp*e - ki*int(e))"""

    def __init__(self, kp, ki, u_max, int_limit):
        self.kp = np.asarray(kp, float)
        self.ki = np.asarray(ki, float)
        self.u_max = np.asarray(u_max, float)
        self.int_limit = np.asarray(int_limit, float)
        self.reset()

    def reset(self):
        self.ie = np.zeros(3)

    def step(self, p, p_d, p_d_dot, dt):
        e = np.asarray(p, float) - np.asarray(p_d, float)
        e[2] = wrap(e[2])
        self.ie = np.clip(self.ie + e * dt, -self.int_limit, self.int_limit)
        v_world = np.asarray(p_d_dot, float) - self.kp * e - self.ki * self.ie
        u = np.clip(rot(p[2]).T @ v_world, -self.u_max, self.u_max)
        return u, e, self.ie.copy()      # "s" slot = integral state for logging


# ---------------- differential-drive (unicycle) tracking: vy = 0 ----------------
def track_errors(p, p_d):
    """errors of reference relative to robot, in ROBOT frame: e_x along, e_y left, e_th heading."""
    dx, dy = p_d[0] - p[0], p_d[1] - p[1]
    c, s = np.cos(p[2]), np.sin(p[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(p_d[2] - p[2])])


class UnicycleSMC:
    """Kinematic sliding-mode trajectory tracker for nonholonomic robots (Yang & Kim, 1999).
    s1 = e_x ,  s2 = e_th + atan(k0 * v_d * e_y)
    reaching: s_dot = -Q sat(s/phi) - P s   ->   v, w below. Output u = [v, 0, w]."""

    def __init__(self, k0, P, Q, phi, u_max, lam=(0.0, 0.0), i_lim=0.3):
        self.k0 = float(k0)
        self.P = np.asarray(P, float)
        self.Q = np.asarray(Q, float)
        self.phi = np.asarray(phi, float)
        self.u_max = np.asarray(u_max, float)
        self.lam = np.asarray(lam, float)          # integral sliding surface weights (ISMC); 0 = classic
        self.i_lim = i_lim
        self.reset()

    def reset(self):
        self.I = np.zeros(2)                       # integrals of [e_x, e_y]

    def step(self, p, p_d, v_d, w_d, vd_dot, dt):
        ex, ey, eth = e = track_errors(p, p_d)
        k0 = self.k0
        den = 1.0 + (k0 * v_d * ey) ** 2
        a_ey, a_vd = k0 * v_d / den, k0 * ey / den             # partials of alpha = atan(k0 v_d e_y)
        self.I = np.clip(self.I + np.array([ex, ey]) * dt, -self.i_lim, self.i_lim)
        # integral sliding surfaces: s1 = e_x + l1 int(e_x),  s2 = e_th + atan(k0 v_d e_y) + l2 int(e_y)
        s = np.array([ex + self.lam[0] * self.I[0], eth + np.arctan(k0 * v_d * ey) + self.lam[1] * self.I[1]])
        r = self.Q * sat(s / self.phi) + self.P * s             # reaching terms
        w = (w_d + a_vd * vd_dot + a_ey * v_d * np.sin(eth) + self.lam[1] * ey + r[1]) / max(1.0 + a_ey * ex, 0.2)
        v = w * ey + v_d * np.cos(eth) + self.lam[0] * ex + r[0]
        u = np.clip(np.array([v, 0.0, w]), -self.u_max, self.u_max)
        return u, e, np.array([s[0], s[1], 0.0])


class Kanayama:
    """Baseline: Kanayama et al. (1990) tracking controller (Lyapunov, no switching).
    v = v_d cos e_th + kx e_x ,  w = w_d + v_d (ky e_y + kth sin e_th)"""

    def __init__(self, kx, ky, kth, u_max):
        self.kx, self.ky, self.kth = float(kx), float(ky), float(kth)
        self.u_max = np.asarray(u_max, float)

    def reset(self):
        pass

    def step(self, p, p_d, v_d, w_d, vd_dot, dt):
        ex, ey, eth = e = track_errors(p, p_d)
        v = v_d * np.cos(eth) + self.kx * ex
        w = w_d + v_d * (self.ky * ey + self.kth * np.sin(eth))
        return np.clip(np.array([v, 0.0, w]), -self.u_max, self.u_max), e, np.zeros(3)


class UnicyclePID:
    """Classical PID baseline for diff-drive tracking (same errors/feedforward as the SMC, no switching):
    v = v_d cos e_th + Kp_x e_x + Ki_x int(e_x)
    w = w_d + Kp_y v_d e_y + Ki_y int(e_y) + Kp_th e_th + Kd_th d(e_th)/dt"""

    def __init__(self, kp_x=1.0, ki_x=0.1, kp_y=10.0, ki_y=1.0, kp_th=1.5, kd_th=0.1, u_max=(0.25, 0.25, 0.8), i_lim=0.2):
        self.kp_x, self.ki_x, self.kp_y, self.ki_y, self.kp_th, self.kd_th = kp_x, ki_x, kp_y, ki_y, kp_th, kd_th
        self.u_max = np.asarray(u_max, float)
        self.i_lim = i_lim
        self.reset()

    def reset(self):
        self.ix = self.iy = 0.0
        self.eth_prev = None

    def step(self, p, p_d, v_d, w_d, vd_dot, dt):
        ex, ey, eth = e = track_errors(p, p_d)
        self.ix = float(np.clip(self.ix + ex * dt, -self.i_lim, self.i_lim))
        self.iy = float(np.clip(self.iy + ey * dt, -self.i_lim, self.i_lim))
        deth = 0.0 if self.eth_prev is None else wrap(eth - self.eth_prev) / dt
        self.eth_prev = eth
        v = v_d * np.cos(eth) + self.kp_x * ex + self.ki_x * self.ix
        w = w_d + self.kp_y * v_d * ey + self.ki_y * self.iy + self.kp_th * eth + self.kd_th * deth
        u = np.clip(np.array([v, 0.0, w]), -self.u_max, self.u_max)
        return u, e, np.array([self.ix, self.iy, 0.0])


class UnicycleFBL:
    """Model-based baseline (kinematic analogue of computed-torque control, CTC):
    input-output feedback linearization of a look-ahead point P = p + l[cos th, sin th].
    P_dot = J(th) [v, w]  ->  [v, w] = J^-1 (P_d_dot + K (P_d - P)).  Exact cancellation if the model is
    right (like CTC); no robustness term -> sensitive to model mismatch / disturbances."""

    def __init__(self, l=0.10, K=1.5, Ki=0.0, u_max=(0.25, 0.25, 0.8)):
        self.l, self.K, self.Ki = l, K, Ki
        self.u_max = np.asarray(u_max, float)
        self.reset()

    def reset(self):
        self.I = np.zeros(2)

    def step(self, p, p_d, v_d, w_d, vd_dot, dt):
        e = track_errors(p, p_d)
        c, s = np.cos(p[2]), np.sin(p[2])
        cd, sd = np.cos(p_d[2]), np.sin(p_d[2])
        P = np.array([p[0] + self.l * c, p[1] + self.l * s])
        Pd = np.array([p_d[0] + self.l * cd, p_d[1] + self.l * sd])
        Pd_dot = np.array([v_d * cd - self.l * w_d * sd, v_d * sd + self.l * w_d * cd])
        err = Pd - P
        self.I = np.clip(self.I + err * dt, -0.2, 0.2)
        a = Pd_dot + self.K * err + self.Ki * self.I
        Jinv = np.array([[c, s], [-s / self.l, c / self.l]])
        v, w = Jinv @ a
        u = np.clip(np.array([v, 0.0, w]), -self.u_max, self.u_max)
        return u, e, np.array([err[0], err[1], 0.0])
