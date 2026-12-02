"""Closed-loop sim: SMC + Frenet planner + CBF on the validated robot model (run-3 identification).
Scenarios: person standing on the figure-8, and a 30 cm / 25 deg push. Run: PYTHONPATH=. python3 test/test_planner.py"""
import math
import sys

import numpy as np

from smc_controller.local_planner import FrenetPlanner, ProgressGovernor, RefPath, cbf_filter
from smc_controller.smc_law import UnicycleSMC, wrap
from smc_controller.trajectory import Trajectory

DT = 0.02
M = dict(vd=.16, vt=.05, vg=.87, wd=.08, wt=.25, wg=.95, skid=-.17)     # validated plant
FF = np.array([.87, 1.0, .93])


def build_path(size=1.0, period=60.0, laps=2):
    tr = Trajectory('figure8', size, period, 'tangent', 3.0)
    T = laps * period + 3.0
    ts = np.arange(0, T, DT)
    pts = np.array([tr.sample(t)[0] for t in ts])
    vel = np.array([np.hypot(*tr.sample(t)[1][:2]) for t in ts])
    return RefPath(pts[:, :2], vel)


def person(cx, cy, r=0.2):
    a = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


def simulate(obstacles=(), push_at=None, push=(0.0, 0.3, 0.44), T=None, seed=0, use_planner=True, verbose=False):
    rng = np.random.default_rng(seed)
    path = build_path()
    ctrl = UnicycleSMC(10.0, [0.6, 1.2], [0.01, 0.03], [0.1, 0.4], [.25, .25, .8])
    plan, gov = FrenetPlanner(), ProgressGovernor(lead=0.35)
    obs = np.vstack(obstacles) if len(obstacles) else np.zeros((0, 2))
    x0, y0, th0, _ = path.at(0.0)
    p = np.array([x0, y0, th0])
    hv, hw = [0.0] * int(M['vd'] / DT), [0.0] * int(M['wd'] / DT)
    fv = fw = 0.0
    q = None
    s_r = 0.0
    log = dict(t=[], ex=[], dmin=[], d=[], blocked=[], cbf=[], s=[])
    T = T or 2 * 60 + 40
    for i in range(int(T / DT)):
        t = i * DT
        if push_at is not None and abs(t - push_at) < DT / 2:          # shove robot
            c, s = math.cos(p[2]), math.sin(p[2])
            p[0] += c * push[0] - s * push[1]; p[1] += s * push[0] + c * push[1]; p[2] = wrap(p[2] + push[2])
            fv = fw = 0.0
        meas = p + rng.normal(0, [.004, .004, .006])
        s_r, d_r = path.project(meas[0], meas[1], s_r)
        _, _, thp, vnom = path.at(s_r)
        dd_r = math.tan(np.clip(wrap(meas[2] - thp), -1.2, 1.2))
        # sensed obstacles: within 3 m
        seen = obs[np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1]) < 3.0] if len(obs) else obs
        if use_planner and (i % 5 == 0 or q is None):                  # 10 Hz replan
            d0, dd0 = plan.start_state(s_r, d_r)
            q = plan.plan(path, s_r, d0, dd0, seen) or q
        go = not (use_planner and plan.blocked)
        s_t = gov.step(s_r, vnom, DT, go=go)
        if s_t >= path.L - 0.02:
            break
        if use_planner and q is not None:
            d, d1, _ = q.eval(s_t)
            d2_, d1b, _ = q.eval(s_t + 0.02)
        else:
            d = d1 = d2_ = d1b = 0.0
        xr, yr = path.frenet_xy(s_t, d)
        _, _, thr0, vref = path.at(s_t)
        _, _, thr1, _ = path.at(s_t + 0.02)
        th_ref = thr0 + math.atan(float(d1))
        th_ref1 = thr1 + math.atan(float(d1b))
        v_d = 0.0 if not go else vref
        w_d = (th_ref1 - th_ref) / 0.02 * v_d
        p_d = np.array([float(xr), float(yr), wrap(th_ref - math.atan(M['skid'] * w_d))])
        u, e, _ = ctrl.step(meas, p_d, v_d, w_d, 0.0, DT)
        v, w, act, dmin = cbf_filter(u, meas, seen)
        u = np.clip(np.array([v, 0, w]) / FF, [-.25, -.25, -.8], [.25, .25, .8])
        hv.append(u[0]); hw.append(u[2])
        av, aw = math.exp(-DT / M['vt']), math.exp(-DT / M['wt'])
        fv = av * fv + (1 - av) * hv.pop(0); fw = aw * fw + (1 - aw) * hw.pop(0)
        vv, ww = M['vg'] * fv, M['wg'] * fw
        vy = M['skid'] * vv * ww
        p = p + np.array([math.cos(p[2]) * vv - math.sin(p[2]) * vy, math.sin(p[2]) * vv + math.cos(p[2]) * vy, ww]) * DT
        p[2] = wrap(p[2])
        # metrics: distance robot->global path, clearance
        sg, dg = path.project(p[0], p[1], s_r)
        clr = np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1]).min() if len(obs) else np.inf
        for k, val in (('t', t), ('ex', abs(dg)), ('dmin', clr), ('d', float(d)), ('blocked', plan.blocked), ('cbf', act), ('s', s_r)):
            log[k].append(val)
    return {k: np.array(v) for k, v in log.items()}, path


def report(name, L, path):
    t = L['t']
    done = L['s'][-1] / path.L * 100
    print(f"{name:34s} progress {done:5.1f}%  path-dev RMSE {np.sqrt((L['ex']**2).mean())*100:5.1f} cm  "
          f"max {L['ex'].max()*100:5.1f} cm  min clearance {L['dmin'].min():5.2f} m  "
          f"max |d| {np.abs(L['d']).max():.2f} m  blocked {L['blocked'].mean()*100:4.1f}%  CBF {L['cbf'].mean()*100:4.1f}%")
    return L


if __name__ == '__main__':
    path = build_path()
    sx, sy = path.frenet_xy(2.0, 0.0)                     # person ON the path, 2 m in
    sx2, sy2 = path.frenet_xy(8.5, 0.05)                  # second person, second lap region
    R = {}
    R['clear'] = report('no obstacle', *simulate())
    R['person'] = report('person on path (r=0.2 m)', *simulate(obstacles=[person(float(sx), float(sy))]))
    R['two'] = report('two people', *simulate(obstacles=[person(float(sx), float(sy)), person(float(sx2), float(sy2))]))
    R['push'] = report('push 30 cm + 25 deg at t=40 s', *simulate(push_at=40.0))
    R['push2'] = report('push 50 cm back-left at t=40 s', *simulate(push_at=40.0, push=(-0.3, 0.4, -0.6)))
    R['both'] = report('person + push', *simulate(obstacles=[person(float(sx), float(sy))], push_at=60.0))
    ok = R['person']['dmin'].min() > 0.16 and R['two']['dmin'].min() > 0.16 and R['push']['s'][-1] > 0.95 * path.L
    print('\nPASS' if ok else '\nCHECK')
    if '--plot' in sys.argv:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(17, 5.5))
        for a, (k, obsl, ttl) in zip(ax, [('person', [person(float(sx), float(sy))], 'person on path'),
                                          ('two', [person(float(sx), float(sy)), person(float(sx2), float(sy2))], 'two people'),
                                          ('push', [], '30 cm push at t=40 s')]):
            L, _ = simulate(obstacles=obsl, push_at=40.0 if k == 'push' else None)
            a.plot(path.x, path.y, 'k--', lw=1, label='reference')
            # re-run to get trajectory xy: approximate via frenet of logged s, d (actual not logged) -> log actual
        plt.close(fig)
