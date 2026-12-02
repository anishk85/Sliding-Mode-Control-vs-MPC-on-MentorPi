#!/usr/bin/env python3
"""Analyze ident.py CSV: per step -> motor delay (IMU gyro), pose delay (Cartographer), speed gain,
direction error. Prints recommended ff_gain / delay_comp for smc_params.yaml.
usage: analyze_ident.py runs/ident_XXX.csv"""
import csv
import math
import sys

import numpy as np

rows = list(csv.DictReader(open(sys.argv[1])))
if len(rows) < 50:
    sys.exit(f'{sys.argv[1]}: only {len(rows)} samples - test did not run (no pose? check Cartographer / mp.sh lidar)')
t = np.array([float(r['t']) for r in rows])
lab = [r['label'] for r in rows]
V = {k: np.array([float(r[k]) for r in rows]) for k in ('vx', 'vy', 'wz', 'x', 'y', 'th', 'gz')}
th_u = np.unwrap(V['th'])


def smooth(a, n=5):
    return np.convolve(a, np.ones(n) / n, 'same')


vxw, vyw, wth = np.gradient(smooth(V['x']), t), np.gradient(smooth(V['y']), t), np.gradient(smooth(th_u), t)
bx = np.cos(th_u) * vxw + np.sin(th_u) * vyw          # body-frame actual velocity
by = -np.sin(th_u) * vxw + np.cos(th_u) * vyw

res = {'vx': [], 'vy': [], 'wz': []}
delays_motor, delays_pose = [], []
i = 0
print(f"{'step':9s} {'cmd':>6s} {'actual':>7s} {'gain':>5s} {'dir err':>8s} {'motor dly':>9s} {'pose dly':>9s}")
while i < len(rows):
    j = i
    while j < len(rows) and lab[j] == lab[i]:
        j += 1
    L = lab[i]
    if L != 'pause':
        seg = slice(i, j)
        axis = 'wz' if L.startswith('rot') else ('vx' if L[:3] in ('fwd', 'bac') else 'vy')
        cmd = V[axis][i]
        act = {'vx': bx, 'vy': by, 'wz': wth}[axis]
        n = j - i
        steady = slice(i + n // 2, j)                                 # second half = steady state
        a_ss = act[steady].mean()
        gain = a_ss / cmd
        def rise(sig, ref):
            k = np.where(np.sign(ref) * sig[seg] > 0.5 * abs(ref))[0]
            return t[i + k[0]] - t[i] if len(k) else float('nan')
        dp = rise(act, a_ss)
        dm = rise(V['gz'][: len(rows)], cmd * 0.9) if axis == 'wz' else float('nan')
        direr = ''
        if axis != 'wz':
            ang = math.degrees(math.atan2(by[steady].mean(), bx[steady].mean()) - math.atan2(V['vy'][i], V['vx'][i]))
            ang = (ang + 180) % 360 - 180
            direr = f'{ang:+.0f} deg'
        res[axis].append(gain)
        if not math.isnan(dm):
            delays_motor.append(dm)
        if not math.isnan(dp):
            delays_pose.append(dp)
        print(f'{L:9s} {cmd:+6.2f} {a_ss:+7.3f} {gain:5.2f} {direr:>8s} {dm*1000 if not math.isnan(dm) else float("nan"):7.0f}ms {dp*1000:7.0f}ms')
    i = j

g = [float(np.median(res[a])) if res[a] else 1.0 for a in ('vx', 'vy', 'wz')]
dly = float(np.median(delays_pose)) if delays_pose else 0.0
print('\nmedian gains  vx %.2f  vy %.2f  wz %.2f' % tuple(g))
if delays_motor:
    print(f'motor delay (gyro, 50% rise): {np.median(delays_motor)*1000:.0f} ms')
print(f'pose delay (Cartographer, 50% rise): {dly*1000:.0f} ms')
print('\n# -> smc_params.yaml')
print(f'ff_gain: [{g[0]:.2f}, {g[1]:.2f}, {g[2]:.2f}]')
print(f'delay_comp: {max(0.0, dly - 0.1):.2f}   # minus ~0.1 s already inside the 50% rise of a first-order response')
