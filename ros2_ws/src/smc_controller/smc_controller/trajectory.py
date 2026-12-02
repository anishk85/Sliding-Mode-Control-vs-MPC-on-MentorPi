"""Reference trajectories. Return p_d = [x, y, theta] and p_d_dot at time t (relative to start)."""
import numpy as np


def _raw(kind, t, a, period):
    w = 2.0 * np.pi / period
    if kind == 'hold':
        return np.zeros(2)
    if kind == 'line':
        return np.array([min(a, a * t / period), 0.0])
    if kind == 'circle':
        return np.array([a * np.sin(w * t), a * (1.0 - np.cos(w * t))])
    if kind == 'figure8':
        return np.array([a * np.sin(w * t), 0.5 * a * np.sin(2.0 * w * t)])
    if kind == 'square':
        side_t = period / 4.0
        k, f = divmod(t % period, side_t)
        f /= side_t
        corners = [(0, 0), (a, 0), (a, a), (0, a), (0, 0)]
        p0, p1 = np.array(corners[int(k)]), np.array(corners[int(k) + 1])
        return p0 + f * (p1 - p0)
    raise ValueError(f'unknown trajectory {kind}')


class Trajectory:
    def __init__(self, kind='circle', size=0.5, period=20.0, heading='fixed', ramp=3.0):
        self.kind, self.size, self.period, self.heading, self.ramp = kind, size, period, heading, ramp

    def _tau(self, t):
        # smooth time warp so reference starts at zero velocity (no step in p_d_dot)
        r = self.ramp
        if r <= 0 or t >= r:
            return t - 0.5 * r if r > 0 else t
        return t * t / (2.0 * r)

    def _xy(self, t):
        return _raw(self.kind, self._tau(max(t, 0.0)), self.size, self.period)

    def sample(self, t, dt=1e-3):
        xy = self._xy(t)
        xy_dot = (self._xy(t + dt) - self._xy(t - dt)) / (2 * dt) if t > dt else (self._xy(t + dt) - xy) / dt
        if self.heading == 'tangent' and np.linalg.norm(xy_dot) > 1e-4:
            th = np.arctan2(xy_dot[1], xy_dot[0])
            d2 = self._xy(t + 2 * dt) - self._xy(t)
            th2 = np.arctan2(d2[1], d2[0]) if np.linalg.norm(d2) > 1e-9 else th
            th_dot = np.arctan2(np.sin(th2 - th), np.cos(th2 - th)) / dt
        else:
            th, th_dot = 0.0, 0.0
        return np.array([xy[0], xy[1], th]), np.array([xy_dot[0], xy_dot[1], th_dot])
