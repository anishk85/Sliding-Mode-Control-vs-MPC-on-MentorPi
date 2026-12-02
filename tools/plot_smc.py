#!/usr/bin/env python3
"""Plot local SMC/MPC/PI or navigation CSVs; never pulls files from the robot."""
import argparse
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/smc_controller'))
from smc_controller.offline_comparison import metrics  # noqa: E402
from smc_controller.smc_law import wrap  # noqa: E402


def load(p):
    with open(p, newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        return None
    data = {}
    for key in rows[0]:
        values = [row[key] for row in rows]
        try:
            data[key] = np.asarray(values, dtype=float)
        except (ValueError, TypeError):
            data[key] = np.asarray(values, dtype=str)  # navigation mode / MPC solve status
    return data


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', nargs='+', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mode', choices=['all', 'track'], default='all', help='filter navigation logs only')
    args = parser.parse_args(argv)
    fig, ax = plt.subplots(2, 3, figsize=(16, 9))
    print('Errors use logged pose vs reference; TV v and TV w are separate (different units).')
    print(f"{'run':38s} {'RMSE cm':>8s} {'max cm':>8s} {'yaw deg':>8s} {'TV v':>8s} {'TV w':>8s} {'solve p95 ms':>12s}")
    plotted = 0
    for file in args.files:
        data = load(file)
        if data is None:
            print(f'{file}: empty'); continue
        if args.mode == 'track' and 'mode' in data:
            mask = data['mode'] == 'track'
            data = {key: values[mask] for key, values in data.items()}
            if not len(data['t']):
                print(f'{file}: no tracking samples'); continue
        summary = metrics(data)
        label = file.stem
        error = np.hypot(data['x'] - data['xd'], data['y'] - data['yd'])
        yaw_error = wrap(data['th'] - data['thd'])
        print(f"{label:38s} {summary['position_rmse_m']*100:8.2f} {summary['position_max_m']*100:8.2f} "
              f"{np.degrees(summary['yaw_rmse_rad']):8.2f} {summary['tv_v']:8.2f} {summary['tv_w']:8.2f} "
              f"{summary.get('ctrl_solve_ms_p95', float('nan')):12.2f}")
        if 'status_counts' in summary:
            print('  solver:', summary['status_counts'])
        x0, y0 = data['xd'][0], data['yd'][0]
        ax[0, 0].plot(data['xd'] - x0, data['yd'] - y0, '--', lw=1., alpha=.5, label=f'{label} reference')
        ax[0, 0].plot(data['x'] - x0, data['y'] - y0, label=label)
        ax[0, 1].plot(data['t'], error * 100, label=label)
        ax[0, 2].plot(data['t'], np.degrees(yaw_error), label=label)
        if 'ctrl_solve_ms' in data:
            ax[1, 0].plot(data['t'], data['ctrl_solve_ms'], label=label)
        ax[1, 1].plot(data['t'], data['vx'], label=f'{label} vx')
        if np.any(data['vy']):
            ax[1, 1].plot(data['t'], data['vy'], '--', label=f'{label} vy')
        ax[1, 2].plot(data['t'], data['wz'], label=label)
        plotted += 1
    if not plotted:
        plt.close(fig)
        parser.error('no nonempty runs to plot')
    titles = ['XY path (translation-aligned, not rotation-aligned) [m]', 'position error [cm]',
              'heading error [deg]', 'controller solve time [ms] (older logs: unavailable)',
              'body velocity command [m/s]', 'yaw rate command [rad/s]']
    for axis, title in zip(ax.flat, titles):
        axis.set_title(title); axis.grid(alpha=.3)
        if axis.lines:
            axis.legend(fontsize=7)
    ax[0, 0].axis('equal'); fig.tight_layout()
    out = args.out or args.files[0].with_name(args.files[0].stem + ('_compare' if len(args.files) > 1 else '') + '.png')
    fig.savefig(out, dpi=100); plt.close(fig)
    print('plot:', out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
