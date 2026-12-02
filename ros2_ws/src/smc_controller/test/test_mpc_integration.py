"""Actual ROS-node methods with mock publishers: no ROS graph, DDS or motors."""
from types import MethodType, SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from nav_msgs.msg import Path
from rclpy.time import Time

from smc_controller.local_planner import AStarRejoin, RefPath
from smc_controller.mpc import UnicycleMPC, declare_mpc_parameters, mpc_from_parameters, DIAGNOSTIC_COLUMNS
from smc_controller.nav_node import NavNode
from smc_controller.smc_node import SMCNode
from smc_controller.trajectory import Trajectory
from test_nav_recovery import harness


def nav_harness():
    n = harness()
    for name in ('_set_mode', '_blocked', '_ps', '_ref_on', 'actuation_watchdog'):
        setattr(n, name, MethodType(getattr(NavNode, name), n))
    params = {'auto_recover': True, 'pose_timeout': .5, 'pose_abort': 1., 'localization.scan_timeout': .5,
              'plan.trigger_dev': .15, 'plan.trigger_time': .3, 'plan.checkpoint_dev': .25,
              'plan.block_horizon': .9, 'plan.max_rejoin_s': 40., 'plan.exit_dev': .08,
              'plan.lead': .35, 'map_frame': 'map', 'skid_comp': -.17,
              'cbf.l': .1, 'cbf.D': .2, 'cbf.gamma': 1.5, 'cbf.stop_r': .25, 'watchdog.enable': False}
    n.g = params.__getitem__
    n.gpath = RefPath([[0., 0.], [.5, 0.], [1., 0.]], [.1, .1, .1])
    n.corners = []; n.ci = 0; n.turning = False; n.corner_xy = (0., 0.)
    n.ctrl = UnicycleMPC(max_solve_time=0.)
    n.astar = AStarRejoin(); n.dt = .02; n.ff = np.array([.87, 1., .93]); n.u_max = np.array([.25, .25, .8])
    n.n_pred = 0; n.mode = 'track'; n.s_prog = .1; n.s_tgt = .15
    n.pose = np.array([.1, 0., 0.]); n.s_left = n.s_join = n.route = None
    n.ok_cnt = 0; n.last_plan = -1.; n.return_to_checkpoint = False; n.u_hist = []; n.act = Path()
    n.obs_time = 20.; n.obs = np.zeros((0, 2)); n.csv = Mock(); n.csv_f = Mock()
    n.stats.update(emax=0.)
    for name in ('mode_pub', 'ref_pose_pub', 'act_path_pub'):
        setattr(n, name, Mock())
    n.guard.ready.return_value = True; n.guard.stationary.return_value = True
    return n


class NodeIntegrationTests(TestCase):
    def test_ros_parameter_factory_matches_declared_defaults(self):
        params = {'u_max': [.25, .25, .8]}
        node = Mock(); node.declare_parameter.side_effect = lambda k, v: params.setdefault(k, v)
        declare_mpc_parameters(node)
        ctrl = mpc_from_parameters(params.__getitem__)
        self.assertIsInstance(ctrl, UnicycleMPC)
        self.assertEqual(ctrl.horizon, 15)
        self.assertEqual(ctrl.prediction_dt, .1)

    def test_nav_uses_mpc_preview_and_safety_filtered_command(self):
        n = nav_harness()
        with patch.object(n.ctrl, 'step', wraps=n.ctrl.step) as step, \
                patch('smc_controller.nav_node.cbf_filter', return_value=(0., 0., True, .15)) as cbf:
            n.loop()
        self.assertIn('reference', step.call_args.kwargs)
        self.assertTrue(np.all(np.diff(step.call_args.kwargs['reference'].poses[:, 0]) >= 0.))
        cbf.assert_called_once()
        cmd = n.cmd_pub.publish.call_args.args[0]
        self.assertEqual((cmd.linear.x, cmd.angular.z), (0., 0.))
        np.testing.assert_array_equal(n.ctrl.applied, [0., 0.])
        self.assertEqual(n.csv.writerow.call_args.args[0][-2], 'converged')
        self.assertEqual(len(n.csv.writerow.call_args.args[0]), 23 + len(DIAGNOSTIC_COLUMNS))

    def test_nav_solver_failure_cannot_be_overridden_by_corner_turn(self):
        n = nav_harness(); n.corners = [(.1, 1.)]
        with patch('smc_controller.mpc.minimize', side_effect=RuntimeError('test failure')):
            n.loop()
        self.assertFalse(n.running)
        for call in n.cmd_pub.publish.call_args_list:
            cmd = call.args[0]
            self.assertEqual((cmd.linear.x, cmd.angular.z), (0., 0.))

    def test_nav_data_wait_updates_mpc_applied_input_to_zero(self):
        n = nav_harness(); n.ctrl.observe_applied([.1, 0., .3])
        n.wait_for_data('test stale pose')
        np.testing.assert_array_equal(n.ctrl.applied, [0., 0.])
        self.assertTrue(n.running)

    def test_time_node_uses_true_preview_and_logs_solver_diagnostics(self):
        params = {'pose_source': 'odom', 'autostart': False, 'pose_timeout': .5,
                  'skid_comp': -.17, 'max_error': .4, 'max_radius': 2.}
        n = SimpleNamespace(g=params.__getitem__, running=True, t0=Time(seconds=18),
                            pose=np.array([.01, 0., 0.]), origin=np.zeros(3), pose_age=lambda: .01,
                            stale_since=None, duration=63., u_hist=[], diff=True, vd_prev=None,
                            dt=.02, ff_gain=np.array([.87, 1., .93]), deadband=np.zeros(3),
                            u_max=np.array([.25, .25, .8]), n_pred=0, ctrl=UnicycleMPC(max_solve_time=0.))
        n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=20))
        n.ref = Trajectory('line', 1., 60., 'tangent', 3.).sample
        n.stats = dict(n=0, se2=0., emax=0., du=0., u_prev=None)
        n._ps = lambda *args: None
        for key in ('stop', 'cmd_pub', 'csv', 'dbg_pub', 'ref_pose_pub'):
            setattr(n, key, Mock())
        with patch.object(n.ctrl, 'step', wraps=n.ctrl.step) as step:
            SMCNode.loop(n)
        n.stop.assert_not_called()
        self.assertIn('reference', step.call_args.kwargs)
        self.assertEqual(len(n.csv.writerow.call_args.args[0]), 17 + len(DIAGNOSTIC_COLUMNS))
        command = n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(command.linear.y, 0.)
        np.testing.assert_allclose(n.ctrl.applied, [command.linear.x * .87, command.angular.z * .93])
