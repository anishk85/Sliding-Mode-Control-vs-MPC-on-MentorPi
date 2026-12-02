"""MPC mathematics / offline regressions. No ROS imports or hardware access."""
from unittest import TestCase
from unittest.mock import patch

import numpy as np
from scipy.optimize import approx_fprime

from smc_controller.local_planner import RefPath
from smc_controller.mpc import UnicycleMPC, Reference, twist_reference, time_reference, path_reference, _Deadline
from smc_controller.offline_comparison import simulate
from smc_controller.trajectory import Trajectory


class MPCTests(TestCase):
    def test_analytic_gradient_matches_finite_difference(self):
        rng = np.random.default_rng(5)
        mpc = UnicycleMPC(horizon=8, max_solve_time=0.)
        mpc.observe_applied([.03, 0., -.2])
        p = np.array([.2, -.1, .3])
        ref = twist_reference([0., 0., .1], .15, .3, .01, 8, .1)
        z = rng.uniform(-.8, .8, 16)
        cost, analytic = mpc.objective(z, p, ref)
        numeric = approx_fprime(z, lambda x: mpc.objective(x, p, ref)[0], 1e-7)
        np.testing.assert_allclose(analytic, numeric, atol=2e-6, rtol=2e-5)
        self.assertGreater(cost, 0.)

    def test_known_euler_rollout(self):
        mpc = UnicycleMPC(horizon=3, prediction_dt=.1)
        states = mpc.rollout(np.zeros(3), np.tile([.1, 0.], (3, 1)))
        np.testing.assert_allclose(states[:, 0], [0., .01, .02, .03])
        np.testing.assert_allclose(states[:, 1:], 0.)

    def test_bounded_output_and_no_strafe(self):
        mpc = UnicycleMPC(max_solve_time=0.)
        for pose in ([0., 0., 0.], [-2., .8, 2.9], [.5, -.3, -.5]):
            u, _, surface = mpc.step(pose, [1., 0., 0.], .2, .3, 0., .02)
            self.assertFalse(mpc.failed, mpc.status)
            self.assertTrue(np.isfinite(u).all())
            self.assertTrue(np.all(np.abs(u) <= mpc.u_max + 1e-12))
            self.assertEqual(u[1], 0.)
            np.testing.assert_array_equal(surface, np.zeros(3))

    def test_heading_wrap_takes_short_rotation(self):
        mpc = UnicycleMPC(max_solve_time=0.)
        u, error, _ = mpc.step([0., 0., np.pi - .03], [0., 0., -np.pi + .03], 0., 0., 0., .02)
        self.assertAlmostEqual(error[2], .06)
        self.assertGreater(u[2], 0.)
        self.assertFalse(mpc.failed)

    def test_true_future_reference_changes_control(self):
        a = UnicycleMPC(max_solve_time=0.); b = UnicycleMPC(max_solve_time=0.)
        straight = twist_reference([0., 0., 0.], .15, 0., 0., a.horizon, a.prediction_dt)
        curve = twist_reference([0., 0., 0.], .15, .5, 0., b.horizon, b.prediction_dt)
        u1, _, _ = a.step([0., 0., 0.], [0., 0., 0.], .15, 0., 0., .02, reference=straight)
        u2, _, _ = b.step([0., 0., 0.], [0., 0., 0.], .15, 0., 0., .02, reference=curve)
        self.assertGreater(u2[2] - u1[2], .1)

    def test_failed_solver_returns_zero_and_clears_warm_start(self):
        mpc = UnicycleMPC(max_solve_time=0.)
        mpc.step([0., 0., 0.], [.1, 0., 0.], .1, 0., 0., .02)
        with patch('smc_controller.mpc.minimize', side_effect=RuntimeError('solver unavailable')):
            u, _, _ = mpc.step([0., 0., 0.], [.1, 0., 0.], .1, 0., 0., .02)
        self.assertTrue(mpc.failed)
        self.assertIsNone(mpc.plan)
        np.testing.assert_array_equal(u, np.zeros(3))

    def test_deadline_before_any_solver_progress_fails_closed(self):
        mpc = UnicycleMPC(max_solve_time=1e-12)
        u, _, _ = mpc.step([0., 0., 0.], [.1, 0., 0.], .1, 0., 0., .02)
        self.assertIn('deadline', mpc.status)
        self.assertFalse(mpc.converged)
        self.assertTrue(mpc.failed)
        np.testing.assert_array_equal(u, np.zeros(3))

    def test_deadline_after_progress_uses_bounded_iterate_and_reports_nonconvergence(self):
        mpc = UnicycleMPC(max_solve_time=0.)

        def limited(fun, z0, callback, **kwargs):
            _, grad = fun(z0)
            candidate = np.clip(z0 - .01 * grad, -1., 1.)
            fun(candidate); callback(candidate)
            raise _Deadline()

        with patch('smc_controller.mpc.minimize', side_effect=limited):
            u, _, _ = mpc.step([0., 0., 0.], [.1, 0., 0.], .1, 0., 0., .02)
        self.assertFalse(mpc.failed)
        self.assertFalse(mpc.converged)
        self.assertEqual(mpc.status, 'time_limit')
        self.assertTrue(np.isfinite(mpc.cost))
        self.assertTrue(np.all(np.abs(u) <= mpc.u_max))

    def test_invalid_inputs_fail_closed(self):
        mpc = UnicycleMPC()
        cases = [([np.nan, 0., 0.], .02, None), ([0., 0., 0.], 0., None),
                 ([0., 0., 0.], .02, Reference(np.zeros((2, 3)), np.zeros((1, 2))))]
        for p, dt, ref in cases:
            u, _, _ = mpc.step(p, [0., 0., 0.], .1, 0., 0., dt, reference=ref)
            self.assertTrue(mpc.failed)
            np.testing.assert_array_equal(u, np.zeros(3))

    def test_invalid_configuration_rejected(self):
        for kwargs in ({'horizon': 1}, {'horizon': 3.5}, {'prediction_dt': 0.}, {'q': [1., -1., 1.]},
                       {'u_max': [0., .2, .8]}, {'max_solve_time': -1.}, {'r': [1.]}, {'max_iterations': 0}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                UnicycleMPC(**kwargs)

    def test_reset_discards_warm_start_and_applied_command(self):
        mpc = UnicycleMPC(max_solve_time=0.)
        mpc.step([0., 0., 0.], [.1, 0., 0.], .1, 0., 0., .02)
        self.assertIsNotNone(mpc.plan)
        mpc.observe_applied([0., 0., 0.])
        np.testing.assert_array_equal(mpc.applied, [0., 0.])
        mpc.reset()
        self.assertIsNone(mpc.plan)
        self.assertEqual(mpc.status, 'idle')


class PreviewTests(TestCase):
    def test_time_preview_matches_trajectory_and_stops_at_end(self):
        tr = Trajectory('circle', 1., 60., 'tangent', 3.)
        ref = time_reference(tr.sample, 5., 10, .1, 5.5)
        np.testing.assert_allclose(ref.poses[0], tr.sample(5.)[0])
        np.testing.assert_allclose(ref.poses[-1], tr.sample(5.5)[0])
        np.testing.assert_array_equal(ref.controls[5:], 0.)

    def test_path_preview_stops_at_corner_or_endpoint(self):
        path = RefPath([[0., 0.], [1., 0.], [1., 1.]], [.2, .2, .2])
        ref = path_reference(path, .95, 15, .1, stop_s=1.)
        self.assertLessEqual(ref.poses[:, 0].max(), 1.)
        np.testing.assert_allclose(ref.poses[:, 1], 0.)
        np.testing.assert_allclose(ref.controls[-1], [0., 0.])


class ClosedLoopTests(TestCase):
    def test_ideal_tracking_and_disturbance_recovery(self):
        data, report = simulate('mpc', duration=12., kind='line', plant='ideal', noise=0.,
                                push=[5., 0., .12, .1])
        self.assertTrue(report['completed'], report)
        error = np.hypot(data['x'] - data['xd'], data['y'] - data['yd'])
        self.assertLess(error[-1], .07)
        self.assertLess(report['position_rmse_m'], .09)
        self.assertTrue(np.all(np.abs(data['vx']) <= .25))

    def test_paired_runs_share_reference_and_scenario(self):
        a, _ = simulate('smc', duration=1., plant='ideal', noise=0.)
        b, _ = simulate('mpc', duration=1., plant='ideal', noise=0.)
        for key in ('t', 'xd', 'yd', 'thd'):
            np.testing.assert_array_equal(a[key], b[key])
        self.assertTrue(np.all(b['vy'] == 0.))
