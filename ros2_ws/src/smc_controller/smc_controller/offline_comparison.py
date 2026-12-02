"""Deterministic, ROS-free SMC/MPC comparison. Simulation, NOT hardware results."""
import argparse
from collections import Counter, deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time

import numpy as np

from .mpc import UnicycleMPC, time_reference, diagnostics, DIAGNOSTIC_COLUMNS, MPC_DEFAULTS
from .smc_law import UnicycleSMC, rot, track_errors, wrap
from .trajectory import Trajectory


LIMITS = np.array([.25, .25, .8])
SMC_SETTINGS = dict(k0=10., P=[.6, 1.2], Q=[.01, .03], phi=[.1, .4])
PLANT = dict(v_delay=.16, v_tau=.05, v_gain=.87, w_delay=.08, w_tau=.25, w_gain=.95, skid=-.17)
FF = np.array([.87, 1., .93])
COLUMNS = ['t', 'x', 'y', 'th', 'xd', 'yd', 'thd', 'ex', 'ey', 'eth',
           'sx', 'sy', 'sth', 'vx', 'vy', 'wz', 'pose_age'] + DIAGNOSTIC_COLUMNS


def metrics(data):
    """Compare measured/logged poses, not a controller-specific error convention."""
    if not len(data['t']):
        raise ValueError('cannot summarize an empty run')
    error = np.hypot(data['x'] - data['xd'], data['y'] - data['yd'])
    yaw = wrap(data['th'] - data['thd'])
    result = dict(samples=len(error), duration_s=float(data['t'][-1] - data['t'][0]),
                  position_rmse_m=float(np.sqrt(np.mean(error ** 2))), position_max_m=float(error.max()),
                  yaw_rmse_rad=float(np.sqrt(np.mean(yaw ** 2))),
                  tv_v=float(np.abs(np.diff(data['vx'])).sum()), tv_w=float(np.abs(np.diff(data['wz'])).sum()),
                  rms_v=float(np.sqrt(np.mean(data['vx'] ** 2))), rms_w=float(np.sqrt(np.mean(data['wz'] ** 2))))
    for column in ('ctrl_solve_ms', 'ctrl_step_ms'):
        if column in data:
            values = data[column][np.isfinite(data[column])]
            if len(values):
                result[column + '_p95'] = float(np.percentile(values, 95))
                result[column + '_max'] = float(values.max())
    if 'ctrl_status' in data:
        result['status_counts'] = dict(Counter(data['ctrl_status']))
    return result


def simulate(controller='mpc', duration=63., dt=.02, kind='figure8', size=1., period=60.,
             plant='identified', seed=1, noise=.003, push=None, mpc_budget=0., horizon=15):
    if controller not in ('smc', 'mpc') or plant not in ('ideal', 'identified'):
        raise ValueError('unknown controller or plant')
    if not np.isfinite([duration, dt, size, period, noise]).all() or min(duration, dt, size, period) <= 0 or noise < 0:
        raise ValueError('duration/dt/size/period must be positive and noise nonnegative')
    if push is not None and (len(push) != 4 or not np.isfinite(push).all() or not 0 <= push[0] < duration):
        raise ValueError('push must be [time within run, dx, dy, dyaw]')
    ctrl = (UnicycleMPC(LIMITS, horizon=horizon, max_solve_time=mpc_budget) if controller == 'mpc'
            else UnicycleSMC(u_max=LIMITS, **SMC_SETTINGS))
    trajectory = Trajectory(kind, size, period, 'tangent', 3.)
    start_heading = trajectory.sample(3.5)[0][2]
    offset = trajectory.sample(0.)[0]
    rotation = rot(-start_heading)

    def sample(t):
        pd, pdot = trajectory.sample(t)
        target = rotation @ (pd - offset)
        target[2] = wrap(pd[2] - start_heading)
        return target, rotation @ pdot

    gain = FF if plant == 'identified' else np.ones(3)
    skid = PLANT['skid'] if plant == 'identified' else 0.
    delay_v = deque([0.] * int(round(PLANT['v_delay'] / dt)))
    delay_w = deque([0.] * int(round(PLANT['w_delay'] / dt)))
    history = deque(maxlen=int(round(.11 / dt)) if plant == 'identified' else 0)
    filtered_pose = deque(maxlen=max(1, int(round(.1 / dt))) if plant == 'identified' else 1)
    rng = np.random.default_rng(seed)
    p = np.zeros(3); fv = fw = 0.; previous_speed = None
    rows = []; reason = 'completed'; pushed = False
    for i in range(int(math.ceil(duration / dt))):
        t = i * dt
        if push is not None and not pushed and t >= push[0]:
            p += np.asarray(push[1:]); p[2] = wrap(p[2]); pushed = True
        measured = p + rng.normal(0., noise, 3) * [1., 1., .5]
        filtered_pose.append(measured.copy())
        buffer = np.asarray(filtered_pose)
        predicted = np.array([*buffer[:, :2].mean(axis=0),
                              measured[2] + wrap(buffer[:, 2] - measured[2]).mean()])
        for previous in history:
            predicted += rot(predicted[2]) @ (previous * gain) * dt
        pd, pdot = sample(t)
        vd = math.cos(pd[2]) * pdot[0] + math.sin(pd[2]) * pdot[1]
        wd = pdot[2]
        target = pd.copy(); target[2] = wrap(pd[2] - math.atan(skid * wd))
        acceleration = 0. if previous_speed is None else (vd - previous_speed) / dt
        previous_speed = vd
        started = time.perf_counter()
        if isinstance(ctrl, UnicycleMPC):
            preview = time_reference(sample, t, ctrl.horizon, ctrl.prediction_dt, duration, skid)
            u, _, surface = ctrl.step(predicted, target, vd, wd, acceleration, dt, reference=preview)
        else:
            u, _, surface = ctrl.step(predicted, target, vd, wd, acceleration, dt)
        elapsed = (time.perf_counter() - started) * 1000.
        u = np.clip(u / gain, -LIMITS, LIMITS)
        if isinstance(ctrl, UnicycleMPC):
            ctrl.observe_applied(u * gain)
        error = track_errors(p, target)
        rows.append([t, *p, *target, *error, *surface, *u, 0., *diagnostics(ctrl, elapsed)])
        if isinstance(ctrl, UnicycleMPC) and ctrl.failed:
            reason = ctrl.status
            break
        history.append(u.copy())
        if plant == 'identified':
            delay_v.append(float(u[0])); delay_w.append(float(u[2]))
            av, aw = math.exp(-dt / PLANT['v_tau']), math.exp(-dt / PLANT['w_tau'])
            fv = av * fv + (1. - av) * delay_v.popleft()
            fw = aw * fw + (1. - aw) * delay_w.popleft()
            v, w = PLANT['v_gain'] * fv, PLANT['w_gain'] * fw
        else:
            v, w = u[0], u[2]
        p += rot(p[2]) @ np.array([v, skid * v * w, w]) * dt
        p[2] = wrap(p[2])
    data = {key: np.asarray([row[j] for row in rows], dtype=str if key == 'ctrl_status' else float)
            for j, key in enumerate(COLUMNS)}
    report = metrics(data)
    report.update(completed=reason == 'completed', reason=reason, controller=controller,
                  push_applied=pushed, requested_duration_s=duration)
    return data, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('runs/local_mpc') / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    parser.add_argument('--duration', type=float, default=63.)
    parser.add_argument('--dt', type=float, default=.02)
    parser.add_argument('--traj', choices=['figure8', 'circle', 'line'], default='figure8')
    parser.add_argument('--size', type=float, default=1.)
    parser.add_argument('--period', type=float, default=60.)
    parser.add_argument('--plant', choices=['ideal', 'identified'], default='identified')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--noise', type=float, default=.003)
    parser.add_argument('--push', nargs=4, type=float, metavar=('TIME', 'DX', 'DY', 'DYAW'))
    parser.add_argument('--mpc-budget', type=float, default=0., help='seconds per solve; 0 for reproducible offline solves')
    parser.add_argument('--horizon', type=int, default=15)
    args = parser.parse_args()
    # Do not overwrite an earlier experiment silently.
    args.out.mkdir(parents=True, exist_ok=False)
    settings = vars(args).copy(); settings['out'] = str(args.out)
    report = dict(simulation_only=True, settings=settings, plant_parameters=PLANT,
                  smc_parameters=SMC_SETTINGS, mpc_parameters={**MPC_DEFAULTS, 'horizon': args.horizon,
                  'max_solve_time': args.mpc_budget}, command_limits=LIMITS.tolist(), ff_gain=FF.tolist(), runs={})
    for controller in ('smc', 'mpc'):
        data, summary = simulate(controller, args.duration, args.dt, args.traj, args.size, args.period,
                                 args.plant, args.seed, args.noise, args.push, args.mpc_budget, args.horizon)
        report['runs'][controller] = summary
        path = args.out / f'{controller}.csv'
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream); writer.writerow(COLUMNS)
            writer.writerows(zip(*(data[key] for key in COLUMNS)))
        print(f"{controller.upper()}: RMSE={summary['position_rmse_m']*100:.2f} cm; "
              f"max={summary['position_max_m']*100:.2f} cm; "
              f"step p95={summary['ctrl_step_ms_p95']:.2f} ms; {summary['reason']}", flush=True)
    with (args.out / 'summary.json').open('w') as stream:
        json.dump(report, stream, indent=2)
    print(f'SIMULATION ONLY. Logs: {args.out}')
    print(f'Plot locally: python3 tools/plot_smc.py {args.out}/smc.csv {args.out}/mpc.csv')
    return 0 if all(run['completed'] for run in report['runs'].values()) else 1
