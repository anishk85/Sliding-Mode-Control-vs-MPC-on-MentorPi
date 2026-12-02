#!/usr/bin/env python3
"""Identify diff-drive plant from a closed-loop SMC run log, then validate by closed-loop replay.
Model per channel c in {v, w}:  y(t) = g_c * LPF_tau_c( u(t - d_c) ) + b_c      (first-order + dead time)
Lateral skid:  vy = k_skid * v * w        Pose noise: white, std from high-pass residual.
usage: model_fit.py runs/<run>.csv [--save model.json]"""
import csv
import json
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/tools/', 1)[0] + '/ros2_ws/src/smc_controller')
from smc_controller.smc_law import UnicycleSMC, wrap          # noqa: E402
from smc_controller.trajectory import Trajectory               # noqa: E402

DT = 0.02


def load(p):
    rows = list(csv.DictReader(open(p)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def sg_deriv(y, t, half=6):
    """local quadratic fit derivative (Savitzky-Golay style), robust to pose jitter"""
    d = np.zeros_like(y)
    for i in range(len(y)):
        a, b = max(0, i - half), min(len(y), i + half + 1)
        c = np.polyfit(t[a:b] - t[i], y[a:b], 2)
        d[i] = c[1]
    return d


def fopdt(u, d_steps, tau, n):
    a = math.exp(-DT / tau) if tau > 0 else 0.0
    y = np.zeros(n)
    for i in range(1, n):
        y[i] = a * y[i - 1] + (1 - a) * u[max(i - d_steps, 0)]
    return y


def fit_channel(u, y, name):
    best = None
    sl = slice(100, len(u) - 10)                      # skip start transient
    for d in range(0, 30):                            # 0..0.58 s
        for tau in (0.02, 0.05, 0.08, 0.12, 0.18, 0.25, 0.35, 0.5):
            x = fopdt(u, d, tau, len(u))[sl]
            A = np.c_[x, np.ones_like(x)]
            (g, b), *_ = np.linalg.lstsq(A, y[sl], rcond=None)
            r = y[sl] - (g * x + b)
            r2 = 1 - r.var() / y[sl].var()
            if best is None or r2 > best['r2']:
                best = dict(delay=d * DT, tau=tau, gain=float(g), bias=float(b), r2=float(r2))
    print(f"{name}: delay {best['delay']*1000:.0f} ms  tau {best['tau']*1000:.0f} ms  gain {best['gain']:.2f}  "
          f"bias {best['bias']:+.3f}  R2 {best['r2']:.2f}")
    return best


def identify(d):
    t, th = d['t'], np.unwrap(d['th'])
    xd, yd, thd = sg_deriv(d['x'], t), sg_deriv(d['y'], t), sg_deriv(th, t)
    v_act = np.cos(th) * xd + np.sin(th) * yd
    vy_act = -np.sin(th) * xd + np.cos(th) * yd
    # commands as SENT to robot (node already divided by ff_gain): recover sent cmd = logged u (logged after ff/clip)
    m = {'v': fit_channel(d['vx'], v_act, 'forward v'), 'w': fit_channel(d['wz'], thd, 'yaw rate w')}
    vw = v_act * thd
    k_skid = float(np.dot(vw, vy_act) / np.dot(vw, vw))
    m['k_skid'] = k_skid
    m['vy_resid_std'] = float((vy_act - k_skid * vw).std())
    print(f"lateral skid: vy = {k_skid:+.3f} * v*w   (residual std {m['vy_resid_std']*100:.1f} cm/s)")
    k = np.ones(11) / 11
    m['noise'] = [float((d[c] - np.convolve(d[c], k, 'same'))[20:-20].std()) for c in ('x', 'y')] + \
                 [float((th - np.convolve(th, k, 'same'))[20:-20].std())]
    print(f"pose noise std (logged, after node averaging): x {m['noise'][0]*100:.2f} cm  y {m['noise'][1]*100:.2f} cm  "
          f"th {math.degrees(m['noise'][2]):.2f} deg")
    return m


def replay(m, P, T, origin, seed=0, raw_noise_scale=2.0):
    """closed loop: same node pipeline (pose_avg, delay_comp predictor, ff_gain) + fitted plant."""
    rng = np.random.default_rng(seed)
    tr = Trajectory('figure8', P['size'], P['period'], 'tangent', 3.0)
    pd0, _ = tr.sample(P.get('align_t', 0.0))
    pd0[:2] = tr.sample(0.0)[0][:2]
    dth0 = origin[2] - pd0[2]
    c0, s0 = math.cos(dth0), math.sin(dth0)
    ctrl = UnicycleSMC(P['k0'], P['P'], P['Q'], P['phi'], [.25, .25, .8])
    ff = np.array([P['ff'][0], 1.0, P['ff'][2]])
    dv, dw = int(round(m['v']['delay'] / DT)), int(round(m['w']['delay'] / DT))
    av, aw = math.exp(-DT / m['v']['tau']), math.exp(-DT / m['w']['tau'])
    hv, hw = [0.0] * max(dv, 1), [0.0] * max(dw, 1)
    p = np.array(origin, float); fv = fw = 0.0
    buf, uh, E, U, vprev = [], [], [], [], None
    npred, navg = int(round(P['delay_comp'] / DT)), max(1, int(round(P['pose_avg'] / DT)))
    sig = np.array(m['noise']) * raw_noise_scale          # raw TF noise is larger than the averaged log
    for i in range(int(T / DT)):
        t = i * DT
        pd, pdd = tr.sample(t)
        dx, dy = pd[0] - pd0[0], pd[1] - pd0[1]
        p_d = np.array([origin[0] + c0 * dx - s0 * dy, origin[1] + s0 * dx + c0 * dy, wrap(pd[2] + dth0)])
        pdot = np.array([c0 * pdd[0] - s0 * pdd[1], s0 * pdd[0] + c0 * pdd[1], pdd[2]])
        buf.append(p + rng.normal(0, sig)); buf = buf[-navg:]
        b = np.array(buf); meas = np.array([b[:, 0].mean(), b[:, 1].mean(), p[2] + np.mean([wrap(q - p[2]) for q in b[:, 2]])])
        q = meas.copy()
        for uo in uh:
            q = q + np.array([math.cos(q[2]) * uo[0] * ff[0], math.sin(q[2]) * uo[0] * ff[0], uo[2] * ff[2]]) * DT
        v_d = math.cos(p_d[2]) * pdot[0] + math.sin(p_d[2]) * pdot[1]
        if P.get('skid_comp'):
            p_d = p_d.copy(); p_d[2] = wrap(p_d[2] - math.atan(P['skid_comp'] * pdot[2]))
        vdd = 0.0 if vprev is None else (v_d - vprev) / DT; vprev = v_d
        u, e, _ = ctrl.step(q, p_d, v_d, pdot[2], vdd, DT)
        u = np.clip(u / ff, [-.25, -.25, -.8], [.25, .25, .8])
        if npred:
            uh.append(u.copy()); uh = uh[-npred:]
        hv.append(u[0]); hw.append(u[2])
        fv = av * fv + (1 - av) * hv.pop(0); fw = aw * fw + (1 - aw) * hw.pop(0)
        v = m['v']['gain'] * fv + m['v']['bias']; w = m['w']['gain'] * fw + m['w']['bias']
        vy = m['k_skid'] * v * w + rng.normal(0, m['vy_resid_std'])
        p = p + np.array([math.cos(p[2]) * v - math.sin(p[2]) * vy, math.sin(p[2]) * v + math.cos(p[2]) * vy, w]) * DT
        p[2] = wrap(p[2])
        E.append(math.hypot(p_d[0] - p[0], p_d[1] - p[1])); U.append(u.copy())
    E = np.array(E); U = np.array(U)
    return E, U


if __name__ == '__main__':
    f = sys.argv[1]
    d = load(f)
    print(f'== identify from {f}  ({len(d["t"])} samples, {d["t"][-1]:.0f} s)')
    m = identify(d)
    P = dict(size=0.5, period=40.0, k0=6.0, P=[1.0, 0.8], Q=[0.01, 0.03], phi=[0.08, 0.4],
             ff=[0.87, 0.70, 0.93], delay_comp=0.11, pose_avg=0.1, align_t=0.0)
    origin = [d['x'][0], d['y'][0], d['th'][0]]
    real = np.hypot(d['ex'], d['ey'])
    print(f"\n== validate: closed-loop replay vs real run")
    print(f"real   : RMSE {np.sqrt((real**2).mean())*100:.2f} cm  max {real.max()*100:.1f} cm  "
          f"v-cmd TV {np.abs(np.diff(d['vx'])).sum():.1f}  w-cmd TV {np.abs(np.diff(d['wz'])).sum():.1f}")
    for sc in (1.0, 2.0, 3.0):
        Es, Us = zip(*[replay(m, P, d['t'][-1], origin, seed=s, raw_noise_scale=sc) for s in range(3)])
        E = np.concatenate(Es)
        tvv = np.mean([np.abs(np.diff(u[:, 0])).sum() for u in Us]); tvw = np.mean([np.abs(np.diff(u[:, 2])).sum() for u in Us])
        print(f"model (raw noise x{sc:.0f}): RMSE {np.sqrt((E**2).mean())*100:.2f} cm  max {E.max()*100:.1f} cm  "
              f"v-cmd TV {tvv:.1f}  w-cmd TV {tvw:.1f}")
    if '--save' in sys.argv:
        out = sys.argv[sys.argv.index('--save') + 1]
        json.dump(m, open(out, 'w'), indent=2); print('saved', out)
