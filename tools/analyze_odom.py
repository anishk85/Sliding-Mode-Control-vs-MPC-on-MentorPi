#!/usr/bin/env python3
"""Analyze odom_test.py output on laptop. Plots each pose source and prints error table.
usage: analyze_odom.py telemetry/<test>_<stamp>.csv        (summary json found automatically)"""
import csv
import json
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

path = sys.argv[1]
base = path[:-4]
rows = defaultdict(list)
for r in csv.DictReader(open(path)):
    rows[r['src']].append({k: (float(v) if k not in ('src', 'seg') else v) for k, v in r.items()})

summary = json.load(open(base + '_summary.json')) if os.path.exists(base + '_summary.json') else None

fig, ax = plt.subplots(2, 2, figsize=(12, 9))
for src in ('odom', 'odom_raw', 'rf2o'):
    d = rows.get(src)
    if not d:
        continue
    x0, y0 = d[0]['x'], d[0]['y']
    ax[0, 0].plot([p['x'] - x0 for p in d], [p['y'] - y0 for p in d], label=src)
    ax[0, 1].plot([p['t'] for p in d], [math.degrees(p['yaw'] - d[0]['yaw']) for p in d], label=src)
    ax[1, 0].plot([p['t'] for p in d], [p['vx'] for p in d], label=f'{src} vx')
    ax[1, 0].plot([p['t'] for p in d], [p['vy'] for p in d], '--', label=f'{src} vy')
if rows.get('imu'):
    d = rows['imu']
    ax[0, 1].plot([p['t'] for p in d], [math.degrees(p['yaw'] - d[0]['yaw']) for p in d], ':', label='imu')
    ax[1, 1].plot([p['t'] for p in d], [p['wz'] for p in d], label='imu gyro z')
if rows.get('cmd'):
    d = rows['cmd']
    ax[1, 0].step([p['t'] for p in d], [p['vx'] for p in d], 'k', where='post', alpha=.5, label='cmd vx')
    ax[1, 0].step([p['t'] for p in d], [p['vy'] for p in d], 'k--', where='post', alpha=.5, label='cmd vy')
    ax[1, 1].step([p['t'] for p in d], [p['wz'] for p in d], 'k', where='post', alpha=.5, label='cmd wz')
for a_, t in zip(ax.flat, ['XY path (start-relative) [m]', 'yaw change [deg] vs t', 'linear vel [m/s] vs t', 'yaw rate [rad/s] vs t']):
    a_.set_title(t); a_.grid(alpha=.3); a_.legend(fontsize=8)
ax[0, 0].axis('equal')
fig.suptitle(os.path.basename(base))
fig.tight_layout()
fig.savefig(base + '.png', dpi=110)
print(f'plot: {base}.png')

if summary:
    print(f"\n{summary['test']}  battery {summary.get('battery_mv')} mV")
    print(f"{'segment':14s} {'source':12s} {'fwd_m':>8s} {'left_m':>8s} {'dyaw':>8s}   err vs truth")
    for s in summary['segments']:
        gt = s.get('ground_truth')
        print(f"{s['label']:14s} {'commanded':12s} {s['cmd_expected']['fwd_m']:8.3f} {s['cmd_expected']['left_m']:8.3f} {s['cmd_expected']['dyaw_deg']:8.1f}")
        if gt:
            print(f"{'':14s} {'TAPE truth':12s} {gt['fwd_m']:8.3f} {gt['left_m']:8.3f} {gt['dyaw_deg']:8.1f}")
        for src, m in s['measured'].items():
            err = ''
            if gt:
                err = f"   d={math.hypot(m['fwd_m']-gt['fwd_m'], m['left_m']-gt['left_m'])*100:5.1f} cm  yaw={m['dyaw_deg']-gt['dyaw_deg']:+6.1f} deg"
            print(f"{'':14s} {src:12s} {m['fwd_m']:8.3f} {m['left_m']:8.3f} {m['dyaw_deg']:8.1f}{err}")
