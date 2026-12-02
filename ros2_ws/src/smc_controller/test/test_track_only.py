"""Controller-only node (smc_track): disturbances are corrected by the controller alone, never by A*."""
from types import MethodType
from unittest import TestCase, main
from unittest.mock import Mock

import numpy as np
from nav_msgs.msg import Path
from rclpy.time import Time
from types import SimpleNamespace

from smc_controller.local_planner import AStarRejoin, RefPath
from smc_controller.nav_node import NavNode
from smc_controller.smc_law import UnicycleFBL, UnicyclePID, UnicycleSMC, wrap
from smc_controller.track_node import NO_REJOIN, TrackOnlyNode
from smc_controller.trajectory import Trajectory
from test_nav_recovery import harness


def track_harness(ctrl):
    n = harness()
    for name in ('_set_mode', '_ps', '_path_msg', '_ref_on', 't_run', 'actuation_watchdog', 'loop', 'stop'):
        setattr(n, name, MethodType(getattr(NavNode, name), n))
    for name in ('_blocked', 'pause'):                       # the only behaviour smc_track changes
        setattr(n, name, MethodType(getattr(TrackOnlyNode, name), n))
    params = {'auto_recover': True, 'pose_timeout': .3, 'localization.scan_timeout': .5, 'pose_abort': 1.0,
              'plan.trigger_dev': NO_REJOIN, 'plan.trigger_time': .3, 'plan.checkpoint_dev': .25,
              'plan.block_horizon': .9, 'plan.max_rejoin_s': 40., 'plan.exit_dev': .08, 'plan.lead': .35,
              'map_frame': 'map', 'skid_comp': -.17, 'cbf.l': .10, 'cbf.D': .20, 'cbf.gamma': 1.5, 'cbf.stop_r': .25,
              'watchdog.enable': False, 'watchdog.w_cmd': .30, 'watchdog.w_min': .08, 'watchdog.still_v': .05,
              'watchdog.time': 1.0}
    n.g = params.__getitem__
    tr = Trajectory('figure8', 1., 60., 'tangent', 3.)
    samples = [tr.sample(t) for t in np.arange(0, 63, .02)]
    n.gpath = RefPath(np.array([p[:2] for p, _ in samples]), np.array([np.linalg.norm(v[:2]) for _, v in samples]))
    n.ctrl = ctrl
    n.astar = AStarRejoin(); n.astar.plan = Mock(side_effect=AssertionError('A* must not run in smc_track'))
    n.dt = .02; n.ff = np.array([.87, 1., .93]); n.u_max = np.array([.25, .25, .8])
    n.n_pred = 6; n.mode = 'track'; n.s_prog = n.s_tgt = 0.
    n.s_left = n.s_join = n.route = None; n.ok_cnt = 0; n.last_plan = -1.
    n.return_to_checkpoint = False; n.u_hist = []; n.act = Path()
    n.gyro_z, n.gyro_t, n.wd_turn, n.wd_still, n.wd_prev = 0., 0., 0., 0., None
    n.stats.update(emax=0.); n.csv = Mock(); n.csv_f = Mock()
    for name in ('mode_pub', 'ref_pose_pub', 'act_path_pub'):
        setattr(n, name, Mock())
    n.guard.ready.return_value = True
    n.obs = np.zeros((0, 2))
    return n


def run(n, steps, disturb=None, obstacles=None):
    now = [100.]
    n.t0 = Time(seconds=100)
    n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=now[0]))
    p = np.array(n.gpath.at(0)[:3]); devs, modes = [], []
    for i in range(steps):
        now[0] = 100 + i * n.dt
        n.obs_time = now[0] - .01; n.pose = p.copy()
        if obstacles is not None:
            n.obs = obstacles
        n.loop()
        if not n.running:
            break
        cmd = n.cmd_pub.publish.call_args.args[0]
        v, w = .87 * cmd.linear.x, .93 * cmd.angular.z
        vy = -.17 * v * w
        c, s = np.cos(p[2]), np.sin(p[2])
        p += np.array([c * v - s * vy, s * v + c * vy, w]) * n.dt
        if disturb:
            p += disturb(i) * n.dt
        p[2] = wrap(p[2])
        sp, d = n.gpath.project(p[0], p[1], n.s_prog, win=0.8)
        devs.append(abs(d)); modes.append(n.mode)
    return np.array(devs), modes


class TrackOnlyTests(TestCase):
    def test_side_pull_is_corrected_by_controller_not_astar(self):
        for ctrl in (UnicycleSMC(10., [.6, 1.2], [.01, .03], [.1, .4], [.25, .25, .8]),
                     UnicyclePID(1.0, .1, 10., .5, 1.0, 0., (.25, .25, .8)),
                     UnicycleFBL(.2, 1.2, 0., (.25, .25, .8))):
            n = track_harness(ctrl)
            # 5 s sideways pull of 0.06 m/s (world y) starting at t = 20 s
            devs, modes = run(n, 2000, disturb=lambda i: np.array([0., .06, 0.]) if 1000 <= i < 1250 else np.zeros(3))
            self.assertTrue(all(m == 'track' for m in modes), type(ctrl).__name__)
            self.assertEqual(n.stats['rejoins'], 0)
            self.assertLess(devs[-100:].max(), 0.05, f'{type(ctrl).__name__} did not recover: {devs[-100:].max():.3f}')

    def test_obstacle_on_path_never_triggers_detour(self):
        n = track_harness(UnicycleSMC(10., [.6, 1.2], [.01, .03], [.1, .4], [.25, .25, .8]))
        x, y, _, _ = n.gpath.at(1.0)
        _, modes = run(n, 800, obstacles=np.array([[float(x), float(y)]]))
        self.assertTrue(all(m == 'track' for m in modes))
        self.assertGreater(n.stats['cbf'], 0)                 # CBF slowed / stopped it instead

    def test_localization_loss_ends_run(self):
        n = track_harness(UnicycleSMC(10., [.6, 1.2], [.01, .03], [.1, .4], [.25, .25, .8]))
        n.pause('pose jump')
        self.assertFalse(n.running)
        self.assertEqual(n._set_mode.__func__, NavNode._set_mode)


if __name__ == '__main__':
    main()
