"""Closed-loop sim: SMC + progress governor + A* rejoin + CBF on the validated robot model.
Run: PYTHONPATH=. python3 test/test_rejoin.py [--plot out.png]"""
import math
import sys

import numpy as np

from smc_controller.local_planner import AStarRejoin, ProgressGovernor, RefPath, align_in_place, cbf_filter, predict_pose, route_needs_replan
from smc_controller.smc_law import UnicycleSMC, wrap
from smc_controller.trajectory import Trajectory

DT = 0.02
M = dict(vd=.16, vt=.05, vg=.87, wd=.08, wt=.25, wg=.95, skid=-.17)
FF = np.array([.87, 1.0, .93])


def build_path(size=1.0, period=60.0, laps=2):
    tr = Trajectory('figure8', size, period, 'tangent', 3.0)
    ts = np.arange(0, laps * period + 3.0, DT)
    pts = np.array([tr.sample(t)[0][:2] for t in ts])
    vel = np.array([np.hypot(*tr.sample(t)[1][:2]) for t in ts])
    return RefPath(pts, vel)


def person(cx, cy, r=0.2):
    a = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


def ref_on(path, s, v):
    x, y, th, _ = path.at(s)
    _, _, th1, _ = path.at(s + 0.03)
    return np.array([float(x), float(y), float(th)]), v, (float(th1) - float(th)) / 0.03 * v


def path_blocked(path, s0, obs, infl, horizon=0.9):
    if not len(obs):
        return False
    s = np.arange(s0, min(s0 + horizon, path.L), 0.05)
    x, y, _, _ = path.at(s)
    D = np.sqrt(((x[:, None] - obs[None, :, 0]) ** 2 + (y[:, None] - obs[None, :, 1]) ** 2).min(axis=1))
    return bool(D.min() < infl)


def simulate(obstacles=(), push_at=None, push=(0.0, 0.3, 0.44), T=170, seed=0):
    rng = np.random.default_rng(seed)
    gpath = build_path()
    ctrl = UnicycleSMC(10.0, [0.6, 1.2], [0.01, 0.03], [0.1, 0.4], [.25, .25, .8])
    astar = AStarRejoin()
    obs = np.vstack(obstacles) if len(obstacles) else np.zeros((0, 2))
    x0, y0, th0, _ = gpath.at(0.0)
    p = np.array([float(x0), float(y0), float(th0)])
    hv, hw = [0.0] * int(M['vd'] / DT), [0.0] * int(M['wd'] / DT)
    fv = fw = 0.0
    # ---- explicit state ----
    mode, s_prog, s_tgt = 'track', 0.0, 0.0        # progress on the 8 (forward only) + reference target
    s_left = s_join = route = None
    ok = 0
    L = dict(t=[], x=[], y=[], dev=[], clr=[], mode=[], s=[])
    for i in range(int(T / DT)):
        t = i * DT
        if push_at is not None and abs(t - push_at) < DT / 2:
            c, s = math.cos(p[2]), math.sin(p[2])
            p[0] += c * push[0] - s * push[1]; p[1] += s * push[0] + c * push[1]; p[2] = wrap(p[2] + push[2])
            fv = fw = 0.0
        meas = p + rng.normal(0, [.004, .004, .006])
        seen = obs[np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1]) < 3.0] if len(obs) else obs
        if mode == 'track':
            sp, d_g = gpath.project(meas[0], meas[1], s_prog, win=0.5)
            s_prog = max(s_prog, sp)                                   # forward only
            if s_prog >= gpath.L - 0.05:
                break
            if abs(d_g) > 0.10 or path_blocked(gpath, s_prog, seen, astar.infl):
                mode, s_left, s_join, route = 'rejoin', s_prog, None, None   # remember where we left
        if mode == 'rejoin':
            d_left = gpath.project(meas[0], meas[1], s_left, win=0.8)[1]
            at_end = route is not None and s_tgt >= route.L - 0.05
            stalled = len(L['x']) > 100 and math.hypot(L['x'][-1] - L['x'][-100], L['y'][-1] - L['y'][-100]) < 0.03
            if at_end:
                sj_e, dj_e = gpath.project(meas[0], meas[1], s_join or s_left, win=0.6)
                if abs(dj_e) < 0.15:                                       # close enough: hand back to SMC tracking
                    mode, s_prog, s_tgt, route, ok = 'track', sj_e, sj_e, None, 0
            if mode == 'rejoin' and i % 10 == 0 and (route_needs_replan(route, meas, seen, astar.infl) or at_end or stalled):
                r, sj = astar.plan(gpath, meas, s_left, seen, s_hint=s_join, d_off=d_left if s_join is None else 0.0)
                if r is not None:
                    route, s_join = r, sj
                    sr, _ = route.project(meas[0], meas[1], 0.0, win=10)
                    s_tgt = sr + 0.3                                    # target ahead of robot on new route
            # exit: back on the 8 at/after the join point, heading aligned
            sj_p, dj = gpath.project(meas[0], meas[1], s_join if s_join else s_left, win=0.6)
            head_ok = abs(wrap(meas[2] - float(gpath.at(sj_p)[2]))) < 0.44
            if s_join is not None and sj_p >= s_join - 0.15 and abs(dj) < 0.08 and head_ok \
                    and not path_blocked(gpath, sj_p, seen, astar.infl):
                ok += 1
                if ok > 15:
                    mode, s_prog, s_tgt, route, ok = 'track', sj_p, sj_p, None, 0
            else:
                ok = 0
        # ---- reference for SMC ----
        if mode == 'track':
            _, _, _, vn = gpath.at(s_prog)
            s_tgt = min(max(s_tgt + vn * DT, s_prog), s_prog + 0.35)
            p_d, v_d, w_d = ref_on(gpath, s_tgt, gpath.at(s_tgt)[3])
        elif route is not None:
            sr, _ = route.project(meas[0], meas[1], max(s_tgt - 0.35, 0.0), win=0.8)
            vn = route.at(s_tgt)[3]
            s_tgt = min(max(s_tgt + vn * DT, sr), sr + 0.35, route.L)
            p_d, v_d, w_d = ref_on(route, s_tgt, vn)
        else:
            p_d, v_d, w_d = meas.copy(), 0.0, 0.0                      # no route yet: hold
        p_d[2] = wrap(p_d[2] - math.atan(M['skid'] * w_d))
        u, e, _ = ctrl.step(meas, p_d, v_d, w_d, 0.0, DT)
        if mode == 'rejoin' and route is not None:
            al = align_in_place(float(route.at(s_tgt)[2]), meas[2])
            if al is not None:
                u = np.array([al[0], 0.0, al[1]])
        v, w, act, dmin = cbf_filter(u, predict_pose(meas, list(zip(hv, [0] * len(hv), hw))[-15:], DT), seen)
        u = np.clip(np.array([v, 0, w]) / FF, [-.25, -.25, -.8], [.25, .25, .8])
        hv.append(u[0]); hw.append(u[2])
        av, aw = math.exp(-DT / M['vt']), math.exp(-DT / M['wt'])
        fv = av * fv + (1 - av) * hv.pop(0); fw = aw * fw + (1 - aw) * hw.pop(0)
        vv, ww = M['vg'] * fv, M['wg'] * fw
        vy = M['skid'] * vv * ww
        p = p + np.array([math.cos(p[2]) * vv - math.sin(p[2]) * vy, math.sin(p[2]) * vv + math.cos(p[2]) * vy, ww]) * DT
        p[2] = wrap(p[2])
        dev = abs(gpath.project(p[0], p[1], s_prog if mode == 'track' else (s_join or s_left), win=0.8)[1])
        clr = np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1]).min() if len(obs) else np.inf
        for k, val in (('t', t), ('x', p[0]), ('y', p[1]), ('dev', dev), ('clr', clr), ('mode', mode == 'rejoin'), ('s', s_prog)):
            L[k].append(val)
    return {k: np.array(v) for k, v in L.items()}, gpath


def report(name, L, gp):
    trk = L['mode'] == 0
    print(f"{name:32s} progress {L['s'][-1]/gp.L*100:5.1f}%  dev(tracking) RMSE {np.sqrt((L['dev'][trk]**2).mean())*100:4.1f} cm  "
          f"max dev {L['dev'].max()*100:5.1f} cm  min clearance {L['clr'].min():4.2f} m  rejoin {L['mode'].mean()*100:4.1f}%  "
          f"time {L['t'][-1]:.0f}s")


if __name__ == '__main__':
    gp = build_path()
    P1 = person(*map(float, gp.frenet_xy(2.0, 0.0)))
    P2 = person(*map(float, gp.frenet_xy(8.5, 0.05)))
    S = {'no obstacle': {}, 'person on path': dict(obstacles=[P1]), 'two people': dict(obstacles=[P1, P2]),
         'push 30 cm + 25 deg': dict(push_at=40.0), 'push 50 cm back-left': dict(push_at=40.0, push=(-0.3, 0.4, -0.6)),
         'push 1 m sideways': dict(push_at=40.0, push=(0.0, 1.0, 1.2)), 'person + push': dict(obstacles=[P1], push_at=60.0)}
    R = {}
    for k, kw in S.items():
        R[k] = simulate(**kw)
        report(k, *R[k])
    if '--plot' in sys.argv:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 3, figsize=(18, 10))
        for a, k in zip(ax.flat, ['person on path', 'two people', 'push 30 cm + 25 deg', 'push 50 cm back-left', 'push 1 m sideways', 'person + push']):
            Lk, _ = R[k]
            a.plot(gp.x, gp.y, 'k--', lw=1, label='reference')
            a.scatter(Lk['x'][Lk['mode'] == 0], Lk['y'][Lk['mode'] == 0], s=1, c='tab:blue', label='tracking')
            a.scatter(Lk['x'][Lk['mode'] == 1], Lk['y'][Lk['mode'] == 1], s=1, c='tab:red', label='A* rejoin')
            for ob in S[k].get('obstacles', []):
                a.add_patch(plt.Circle(ob.mean(axis=0), 0.2, color='gray'))
            a.set_title(k); a.axis('equal'); a.grid(alpha=.3); a.legend(fontsize=7, markerscale=6)
        fig.tight_layout(); fig.savefig(sys.argv[sys.argv.index('--plot') + 1], dpi=90)
        print('plot saved')
