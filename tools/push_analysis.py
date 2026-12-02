#!/usr/bin/env python3
"""Push-by-push disturbance analysis for controller-only runs (smc_track CSVs).

usage: push_analysis.py run1.csv run2.csv ... [--out plot.png]
Event = cross-track deviation rises above START (8 cm). Measured per event:
  peak    : max deviation           rec_t : time from peak until dev < SETTLE (3 cm) for 0.5 s
  ovs     : deviation on the far side after crossing back (signed lateral error sign change)
  effort  : total variation of v and w during recovery
  cbf     : CBF active during the event -> safety filter was driving, event marked and excluded from the stats
"""
import argparse
import csv
import os

import numpy as np

START, SETTLE, HOLD, MAX_EV = 0.08, 0.03, 0.5, 15.0


def load(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: np.array([float(r[k]) for r in rows])
    return dict(t=f('t'), dev=f('dev'), ey=f('ey'), v=f('vx'), w=f('wz'), cbf=f('cbf'),
                mode=np.array([r['mode'] for r in rows]), xd=f('xd'), yd=f('yd'))


def events(d):
    t, dev = d['t'], d['dev']
    out, i, n = [], 0, len(t)
    while i < n:
        if dev[i] > START and d['mode'][i] == 'track':
            i0 = i
            while i0 > 0 and dev[i0 - 1] > SETTLE and t[i] - t[i0 - 1] < 3.0:
                i0 -= 1                                            # back to where the push began
            j, settled_since, ip = i, None, i
            while j < n and t[j] - t[i] < MAX_EV:
                if dev[j] > dev[ip]:
                    ip = j
                if dev[j] < SETTLE:
                    settled_since = settled_since if settled_since is not None else j
                    if t[j] - t[settled_since] >= HOLD:
                        break
                else:
                    settled_since = None
                j += 1
            rec = settled_since is not None and j < n and t[j] - t[i] < MAX_EV
            k = slice(ip, (settled_since if rec else j) + 1)
            s0 = np.sign(d['ey'][ip])
            after = d['ey'][k] * -s0
            out.append(dict(t0=t[i0], tp=t[ip], peak=dev[ip], rec=rec,
                            rec_t=(t[settled_since] - t[ip]) if rec else np.nan,
                            ovs=max(0.0, after.max()) if len(after) else 0.0,
                            tv_v=np.abs(np.diff(d['v'][k])).sum(), tv_w=np.abs(np.diff(d['w'][k])).sum(),
                            cbf=bool(d['cbf'][i0:j + 1].any())))
            i = j + 1
        else:
            i += 1
    return out


def speed(d):
    k = d['mode'] == 'track'
    dt = np.diff(d['t'])
    s = np.hypot(np.diff(d['xd']), np.diff(d['yd']))[dt > 0] / dt[dt > 0]
    return float(np.median(s)) if len(s) else np.nan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='+')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    res = {}
    print(f"{'run':28s} {'#':>2s} {'t_push':>6s} {'peak cm':>7s} {'recover s':>9s} {'overshoot cm':>12s} {'TV v':>5s} {'TV w':>5s}  note")
    for f in a.files:
        d = load(f); name = os.path.basename(f).replace('.csv', '')
        ev = events(d); res[name] = (ev, speed(d))
        for n, e in enumerate(ev, 1):
            note = 'CBF active (excluded)' if e['cbf'] else ('' if e['rec'] else 'not recovered')
            print(f"{name:28s} {n:2d} {e['tp']:6.1f} {e['peak']*100:7.1f} {e['rec_t']:9.2f} {e['ovs']*100:12.1f} "
                  f"{e['tv_v']:5.2f} {e['tv_w']:5.2f}  {note}")
    print('\nsummary (clean events only = no CBF, recovered)')
    print(f"{'run':28s} {'ref speed':>9s} {'events':>6s} {'mean peak':>9s} {'mean rec s':>10s} {'rec s per 10 cm':>15s} {'mean ovs cm':>11s}")
    for name, (ev, sp) in res.items():
        c = [e for e in ev if e['rec'] and not e['cbf']]
        if not c:
            print(f"{name:28s} {sp:9.3f} {0:6d}"); continue
        pk = np.array([e['peak'] for e in c]); rt = np.array([e['rec_t'] for e in c])
        print(f"{name:28s} {sp:9.3f} {len(c):6d} {pk.mean()*100:8.1f}  {rt.mean():10.2f} {np.mean(rt / (pk * 10)):15.2f} "
              f"{np.mean([e['ovs'] for e in c])*100:11.1f}")
    if a.out:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(14, 5.5))
        for name, (ev, sp) in res.items():
            c = [e for e in ev if e['rec'] and not e['cbf']]
            x = [e['peak'] * 100 for e in c]
            ax[0].scatter(x, [e['rec_t'] for e in c], s=60, label=f'{name} ({sp:.2f} m/s)')
            ax[1].scatter(x, [e['ovs'] * 100 for e in c], s=60, label=name)
        ax[0].set_xlabel('push size: peak deviation [cm]'); ax[0].set_ylabel('recovery time to < 3 cm [s]')
        ax[1].set_xlabel('push size: peak deviation [cm]'); ax[1].set_ylabel('overshoot past path [cm]')
        for x in ax:
            x.grid(alpha=.3); x.legend(fontsize=9)
        ax[0].set_title('Recovery after each push (controller only, CBF-free events)')
        ax[1].set_title('Overshoot after each push')
        fig.tight_layout(); fig.savefig(a.out, dpi=110)
        print('plot:', a.out)


if __name__ == '__main__':
    main()
