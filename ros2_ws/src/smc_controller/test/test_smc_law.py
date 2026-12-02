"""Offline check: SMC vs PI on a kinematic mecanum model with actuator lag, latency, pose noise and
bounded disturbance (no ROS). Run: PYTHONPATH=. python3 test/test_smc_law.py"""
import numpy as np
from smc_controller.smc_law import SMC, PIBaseline, rot, wrap
from smc_controller.trajectory import Trajectory

U_MAX = [0.25, 0.25, 0.8]


def run(ctrl, kind='figure8', heading='fixed', T=63.0, dt=0.02, lag=0.15, delay=3, noise=0.005, dist=0.04, slip=0.9):
    traj = Trajectory(kind, 0.5, 30.0, heading, 3.0)
    rng = np.random.default_rng(1)
    p = np.array([0.05, -0.05, 0.1])
    v = np.zeros(3)
    buf = [np.zeros(3)] * delay
    e_hist, u_hist = [], []
    for i in range(int(T / dt)):
        t = i * dt
        pd, pdd = traj.sample(t)
        meas = p + noise * rng.standard_normal(3) * np.array([1, 1, 0.5])
        u, e, _ = ctrl.step(meas, pd, pdd, dt)
        buf.append(u); u_applied = buf.pop(0)                   # latency
        v += (slip * u_applied - v) * dt / lag                  # motor lag + wheel slip (10% speed loss)
        d = dist * np.array([np.sin(0.4 * t) + 0.5, np.cos(0.3 * t), 0.3])   # push / floor slope (bias + slow)
        p = p + (rot(p[2]) @ v + d) * dt
        p[2] = wrap(p[2])
        tr = np.array(pd) - p; tr[2] = wrap(tr[2])
        e_hist.append(np.hypot(tr[0], tr[1])); u_hist.append(u)
    e = np.array(e_hist[int(10 / dt):]); u = np.array(u_hist)
    return np.sqrt((e ** 2).mean()), e.max(), np.abs(np.diff(u, axis=0)).sum()


def test_compare():
    res = {}
    for name, c in [('SMC', SMC([1, 1, 1], [0.05, 0.05, 0.1], [0.5, 0.5, 0.8], [0.05, 0.05, 0.1], U_MAX, [0.3, 0.3, 0.5])),
                    ('PI ', PIBaseline([1, 1, 1], [0.2, 0.2, 0.2], U_MAX, [0.3, 0.3, 0.5]))]:
        for heading in ('fixed', 'tangent'):
            c.reset()
            rmse, emax, tv = run(c, heading=heading)
            res[(name, heading)] = rmse
            print(f'{name} figure8 {heading:7s}  RMSE={rmse*100:5.2f} cm  max={emax*100:5.2f} cm  control TV={tv:6.2f}')
            assert emax < 0.15, (name, heading, emax)
    return res


if __name__ == '__main__':
    test_compare()
