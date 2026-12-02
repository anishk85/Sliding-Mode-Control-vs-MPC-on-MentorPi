"""Closed-loop: real NavNode.loop writes 'ANISH' on the validated robot model (delays/lag/gain/skid).
Run with ROS env: PYTHONPATH=.:$PYTHONPATH python3 -m pytest -q test/test_text_writing.py  (or python3 ... --plot out.png)"""
import math
import sys
from types import MethodType, SimpleNamespace
from unittest import TestCase, main
from unittest.mock import Mock

import numpy as np
from nav_msgs.msg import Path
from rclpy.time import Time

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from test_nav_recovery import harness  # noqa: E402

from smc_controller.local_planner import AStarRejoin, RefPath  # noqa: E402
from smc_controller.nav_node import NavNode  # noqa: E402
from smc_controller.smc_law import UnicycleSMC, wrap  # noqa: E402
from smc_controller.text_path import build_text_path  # noqa: E402

M = dict(vd=.16, vt=.05, vg=.87, wd=.08, wt=.25, wg=.95, skid=-.17)   # validated plant


def run_text(text='ANISH', T=400.0, push_at=None, seed=0):
    rng = np.random.default_rng(seed)
    n = harness()
    for name in ('_set_mode', '_blocked', '_ps', '_path_msg', '_ref_on', 't_run', 'actuation_watchdog'):
        setattr(n, name, MethodType(getattr(NavNode, name), n))
    params = {'auto_recover': True, 'pose_timeout': .3, 'localization.scan_timeout': .5,
              'plan.trigger_dev': .15, 'plan.trigger_time': .3, 'plan.checkpoint_dev': .25,
              'plan.block_horizon': .9, 'plan.max_rejoin_s': 40., 'plan.exit_dev': .08, 'plan.lead': .35,
              'map_frame': 'map', 'skid_comp': -.17, 'cbf.l': .10, 'cbf.D': .20, 'cbf.gamma': 1.5, 'cbf.stop_r': .25,
              'watchdog.enable': True, 'watchdog.w_cmd': .30, 'watchdog.w_min': .08, 'watchdog.still_v': .05, 'watchdog.time': 1.0}
    n.g = params.__getitem__
    origin = np.array([0.0, 0.0, 0.0])
    tp = build_text_path(text, 0.5)
    n.gpath = RefPath(tp['xy'], np.full(len(tp['xy']), 0.08))
    sc = np.r_[0.0, np.cumsum(np.hypot(np.diff(tp['xy'][:, 0]), np.diff(tp['xy'][:, 1])))]
    n.corners = [(0.0, tp['first_heading'])] + [(float(sc[i]), h) for i, h in tp['corners']]
    n.ci, n.turning, n.corner_xy = 0, False, (0., 0.)
    n.ctrl = UnicycleSMC(40., [.6, 1.2], [.01, .03], [.1, .4], [.25, .25, .8])   # text.k0
    n.astar = AStarRejoin(); n.dt = .02; n.ff = np.array([.87, 1., .93]); n.u_max = np.array([.25, .25, .8])
    n.n_pred = 6; n.mode = 'track'; n.s_prog = n.s_tgt = 0.
    n.s_left = n.s_join = n.route = None; n.ok_cnt = 0; n.last_plan = -1.
    n.return_to_checkpoint = False; n.u_hist = []; n.act = Path()
    n.gyro_z, n.gyro_t, n.wd_turn, n.wd_still, n.wd_prev = 0., 0., 0., 0., None
    n.stats.update(emax=0.); n.csv = Mock()
    for name in ('mode_pub', 'ref_pose_pub', 'act_path_pub'):
        setattr(n, name, Mock())
    n.t0 = Time(seconds=100)
    n.obs = np.zeros((0, 2)); now = [100.]
    n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=now[0]))
    n.guard.ready.return_value = True; n.guard.stationary.return_value = True
    stopped = []
    n.stop = lambda why: stopped.append(why)
    p = origin.copy(); hv, hw = [0.] * int(M['vd'] / .02), [0.] * int(M['wd'] / .02); fv = fw = 0.
    X = []
    import time as _t
    for i in range(int(T / n.dt)):
        now[0] = 100 + i * n.dt
        n.obs_time = now[0] - .01; n.pose = p + rng.normal(0, [.003, .003, .004])
        if push_at is not None and i == int(push_at / n.dt):
            p = p + np.array([0.0, 0.18, 0.3])
        n.loop()
        if stopped:
            break
        cmd = n.cmd_pub.publish.call_args.args[0]
        hv.append(cmd.linear.x); hw.append(cmd.angular.z)
        av, aw = math.exp(-n.dt / M['vt']), math.exp(-n.dt / M['wt'])
        fv = av * fv + (1 - av) * hv.pop(0); fw = aw * fw + (1 - aw) * hw.pop(0)
        v, w = M['vg'] * fv, M['wg'] * fw; vy = M['skid'] * v * w
        n.gyro_z, n.gyro_t = w, _t.time()
        c, s = math.cos(p[2]), math.sin(p[2])
        p = p + np.array([c * v - s * vy, s * v + c * vy, w]) * n.dt; p[2] = wrap(p[2])
        X.append((p[0], p[1], n.mode == 'track'))
    X = np.array(X)
    ink = tp['xy'][tp['ink']]
    d = np.sqrt(((X[:, None, 0] - ink[None, :, 0]) ** 2 + (X[:, None, 1] - ink[None, :, 1]) ** 2).min(axis=1))
    # coverage: how much of the ink was driven over within 5 cm
    dc = np.sqrt(((ink[:, None, 0] - X[None, :, 0]) ** 2 + (ink[:, None, 1] - X[None, :, 1]) ** 2).min(axis=1))
    return dict(stopped=stopped, t=len(X) * n.dt, corners_done=n.ci, n_corners=len(n.corners),
                coverage=float((dc < 0.05).mean()), ink_dev_p95=float(np.percentile(dc, 95)), X=X, tp=tp, events=n.events)


class TextWritingTests(TestCase):
    def test_writes_anish_completely(self):
        r = run_text()
        print(f"\nANISH: stop={r['stopped']} t={r['t']:.0f}s corners {r['corners_done']}/{r['n_corners']} "
              f"ink coverage {r['coverage']*100:.0f}% (within 5 cm)  ink p95 gap {r['ink_dev_p95']*100:.1f} cm")
        self.assertEqual(r['stopped'], ['done'])
        self.assertEqual(r['corners_done'], r['n_corners'])
        self.assertGreater(r['coverage'], 0.90)


if __name__ == '__main__':
    if '--plot' in sys.argv:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        r = run_text()
        xy, ink = r['tp']['xy'], r['tp']['ink']
        plt.figure(figsize=(13, 3.8))
        plt.scatter(xy[ink, 0], xy[ink, 1], s=3, c='g', label='ink (letters)')
        plt.plot(r['X'][:, 0], r['X'][:, 1], 'r-', lw=1, label='robot (sim, validated model)')
        plt.axis('equal'); plt.grid(alpha=.3); plt.legend(fontsize=8)
        plt.title(f"ANISH  t={r['t']:.0f}s  corners {r['corners_done']}/{r['n_corners']}  ink coverage {r['coverage']*100:.0f}%  stop={r['stopped']}")
        plt.tight_layout(); plt.savefig(sys.argv[sys.argv.index('--plot') + 1], dpi=90); print('saved')
    else:
        main()
