"""Exercise actual NavNode recovery methods without starting ROS or motors."""
from types import MethodType, SimpleNamespace
from unittest import TestCase, main
from unittest.mock import Mock

import numpy as np
from nav_msgs.msg import Path
from rclpy.time import Time
from std_srvs.srv import Trigger

from smc_controller.local_planner import RefPath
from smc_controller.nav_node import NavNode
from smc_controller.local_planner import AStarRejoin
from smc_controller.smc_law import UnicycleSMC, wrap
from smc_controller.trajectory import Trajectory


def harness():
    n = SimpleNamespace()
    for name in ('pause', 'srv_pause', 'srv_resume', 'loop', 'start', 'stop', 'wait_for_data', 'end_data_wait'):
        setattr(n, name, MethodType(getattr(NavNode, name), n))
    n.running = True; n.paused = False; n.auto_resume = False
    n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=20))
    n.g = lambda k: {'auto_recover': True, 'pose_timeout': 0.5, 'pose_abort': 1.0}[k]
    n.gpath = RefPath([[0, 0], [1, 0], [1, 1]], [0.1] * 3)
    n.s_prog = 0.75; n.s_tgt = 0.9; n.t0 = Time(seconds=10)
    n.cmd_pub = Mock(); n.route_pub = Mock(); n.ctrl = Mock()
    n.u_hist = [[0.1, 0, 0]]; n.pose_buf = [[0, 0, 0]]
    n._path_msg = lambda _: Path()
    n._empty_path = lambda: Path()
    n.data_wait_since = None
    n._set_mode = Mock(); n.read_pose = Mock(); n.pose_age = lambda: 0.01
    n.guard = Mock(); n.guard.search = None; n.guard.ready.return_value = False
    n.guard.map_obstacles.return_value = np.zeros((0, 2))
    n.t_run = lambda: 10.0
    n.stats = dict(rejoins=0, n=0, se2=0, clr=1, cbf=0)
    n.events = []; n.csv = None; n.csv_path = 'test.csv'; n.get_logger = Mock
    return n


class RecoveryTests(TestCase):
    def test_temporary_pose_delay_stops_without_discarding_route(self):
        n = harness(); n.mode = 'rejoin'
        route = object(); n.route = route; n.s_left = .75; n.s_join = .75
        n.pose_age = lambda: .65
        n.loop()
        self.assertIs(n.route, route)
        self.assertFalse(n.paused)
        self.assertEqual(n.mode, 'rejoin')
        self.assertEqual(n.cmd_pub.publish.call_args.args[0].linear.x, 0.)
        self.assertIsNotNone(n.data_wait_since)
        n.guard.recover.assert_not_called()
        n.end_data_wait()
        self.assertIs(n.route, route)
        self.assertIsNone(n.data_wait_since)

    def test_long_data_outage_holds_without_advancing_checkpoint(self):
        n = harness(); n.mode = 'rejoin'; n.route = object(); n.s_left = .75
        n.wait_for_data('TF delayed')
        n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=22))
        n.wait_for_data('TF still delayed')
        self.assertTrue(n.paused)
        self.assertEqual(n.s_prog, .75)
        self.assertEqual(n.s_left, .75)

    def test_real_control_loop_returns_after_pickup_and_resumes_figure8(self):
        n = harness()
        for name in ('_set_mode', '_blocked', '_ps', '_path_msg', '_ref_on', 't_run', 'actuation_watchdog'):
            setattr(n, name, MethodType(getattr(NavNode, name), n))
        params = {'auto_recover': True, 'pose_timeout': .3, 'localization.scan_timeout': .5,
                  'plan.trigger_dev': .1, 'plan.trigger_time': .3, 'plan.checkpoint_dev': .25,
                  'plan.block_horizon': .9, 'plan.max_rejoin_s': 40.,
                  'plan.exit_dev': .08, 'plan.lead': .35, 'map_frame': 'map', 'skid_comp': -.17,
                  'cbf.l': .10, 'cbf.D': .20, 'cbf.gamma': 1.5, 'cbf.stop_r': .25,
                  'watchdog.enable': True, 'watchdog.w_cmd': .30, 'watchdog.w_min': .08,
                  'watchdog.still_v': .05, 'watchdog.time': 1.0}
        n.g = params.__getitem__
        tr = Trajectory('figure8', 1., 60., 'tangent', 3.)
        samples = [tr.sample(t) for t in np.arange(0, 123, .02)]
        n.gpath = RefPath(np.array([p[:2] for p, _ in samples]), np.array([np.linalg.norm(v[:2]) for _, v in samples]))
        original = np.c_[n.gpath.x, n.gpath.y].copy()
        n.ctrl = UnicycleSMC(10., [.6, 1.2], [.01, .03], [.1, .4], [.25, .25, .8])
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
        p = np.array(n.gpath.at(0)[:3]); checkpoint = None
        returned = False
        for i in range(6000):
            now[0] = 100 + i * n.dt
            n.obs_time = now[0] - .01; n.pose = p.copy()
            if i == 1000:
                checkpoint = n.s_prog
                p += np.array([.7, .7, .8]); n.pose = p.copy()
                n.pause('simulated pickup: TF/scan agreement lost')
                n.guard.ready.return_value = False
            if i == 1100:
                n.guard.ready.return_value = True
            n.loop()
            cmd = n.cmd_pub.publish.call_args.args[0]
            if 1000 <= i < 1100:
                self.assertEqual((cmd.linear.x, cmd.angular.z), (0., 0.))
            v, w = .87 * cmd.linear.x, .93 * cmd.angular.z
            vy = -.17 * v * w
            c, s = np.cos(p[2]), np.sin(p[2])
            p += np.array([c*v - s*vy, s*v + c*vy, w]) * n.dt
            p[2] = wrap(p[2])
            if checkpoint is not None and i > 1100 and n.mode == 'track':
                returned = True
                if n.s_prog > checkpoint + .5:
                    break
        self.assertTrue(returned, (n.events[-10:], p, n.gpath.at(checkpoint), n.s_tgt,
                                   None if n.route is None else n.route.L))
        self.assertGreater(n.s_prog, checkpoint + .5, n.events[-10:])
        np.testing.assert_array_equal(np.c_[n.gpath.x, n.gpath.y], original)

    def test_automatic_hold_and_resume_keeps_path_and_progress(self):
        n = harness(); path = n.gpath; xy = np.c_[path.x, path.y].copy()
        n.pause('lidar/map mismatch')
        n.pause('pose jumped again')
        self.assertEqual(n.s_left, 0.75)
        self.assertTrue(n.paused)
        n.loop()
        self.assertTrue(n.paused)
        self.assertEqual(n.cmd_pub.publish.call_args.args[0].linear.x, 0)
        n.guard.ready.return_value = True
        n.loop()
        self.assertFalse(n.paused)
        self.assertIs(n.gpath, path)
        np.testing.assert_array_equal(np.c_[path.x, path.y], xy)
        self.assertTrue(n.return_to_checkpoint)
        self.assertEqual(n.s_left, 0.75)
        self.assertEqual(n.s_prog, 0.75)
        n._set_mode.assert_called_with('rejoin', 'returning to ORIGINAL checkpoint s=0.75')

    def test_operator_pause_never_automatically_resumes(self):
        n = harness()
        n.srv_pause(None, Trigger.Response())
        n.guard.ready.return_value = True
        n.loop()
        self.assertTrue(n.paused)
        n.guard.recover.assert_not_called()

    def test_repeated_start_cannot_reanchor_active_or_recovering_run(self):
        n = harness()
        n.read_pose.side_effect = AssertionError('must not obtain new origin')
        self.assertFalse(n.start()[0])
        n.paused = True
        self.assertFalse(n.start()[0])

    def test_estop_cancels_recovery_and_cannot_auto_resume(self):
        n = harness()
        n.pause('lost')
        n.stop('E-STOP')
        self.assertFalse(n.running)
        n.guard.cancel_recovery.assert_called_once()
        n.guard.ready.return_value = True
        n.loop()
        n.guard.recover.assert_not_called()


if __name__ == '__main__':
    main()


class WatchdogTests(TestCase):
    """motor board silently ignoring commands must be detected within ~1 s"""

    def _node(self):
        import time as _time
        n = SimpleNamespace(dt=.02, u_hist=[], gyro_z=0., gyro_t=_time.time(), wd_turn=0., wd_still=0., wd_prev=None)
        params = {'watchdog.enable': True, 'watchdog.w_cmd': .30, 'watchdog.w_min': .08, 'watchdog.still_v': .05, 'watchdog.time': 1.0}
        n.g = params.__getitem__
        n.actuation_watchdog = MethodType(NavNode.actuation_watchdog, n)
        return n

    def test_turn_command_without_gyro_response_trips(self):
        import time as _time
        n = self._node(); p = np.zeros(3); tripped_at = None
        for i in range(100):
            n.gyro_t = _time.time(); n.gyro_z = 0.0                     # board ignores the turn
            u = np.array([0., 0., .6])
            if n.actuation_watchdog(u, p) and tripped_at is None:
                tripped_at = i * n.dt
            n.u_hist.append(u)
        self.assertIsNotNone(tripped_at); self.assertLess(tripped_at, 1.2)

    def test_obeyed_turn_never_trips(self):
        import time as _time
        n = self._node(); p = np.zeros(3)
        for i in range(200):
            n.gyro_t = _time.time(); n.gyro_z = .55
            u = np.array([0., 0., .6])
            self.assertFalse(n.actuation_watchdog(u, p)); n.u_hist.append(u)

    def test_moving_while_commanded_still_trips(self):
        n = self._node(); p = np.zeros(3); tripped = False
        for i in range(150):
            u = np.zeros(3)
            p = p + np.array([.13 * n.dt, 0., 0.])                    # keeps rolling at its last speed
            tripped = tripped or n.actuation_watchdog(u, p)
            n.u_hist.append(u)
        self.assertTrue(tripped)
