"""Realistic MS200 sampling / delayed Cartographer TF regressions, no hardware."""
import math
from concurrent.futures import Future
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from smc_controller.localization import ScanStability
from smc_controller.localization_guard import LocalizationGuard
from smc_controller.trajectory import Trajectory
from test_nav_recovery import harness


def scan(stamp, count=720, phase=0.0, displacement=0.0):
    m = LaserScan()
    m.header.stamp = Time(seconds=stamp).to_msg(); m.header.frame_id = 'lidar_frame'
    m.angle_min = phase
    m.angle_increment = float((2 * math.pi - .01) / (count - 1))
    m.range_min = .05; m.range_max = 12.
    angles = phase + np.arange(count) * m.angle_increment
    m.ranges = (2. + .3 * np.sin(angles) + .2 * np.sin(3 * angles) + displacement).tolist()
    return m


class SamplingTests(TestCase):
    def test_variable_length_and_angle_origin_do_not_restart_stillness(self):
        stable = ScanStability()
        sizes = [718, 720, 719, 723, 717, 721, 724, 720, 716, 722]
        for i, count in enumerate(sizes):
            m = scan(1. + .1 * i, count, phase=.002 * (i % 3))
            stable.update(m.ranges, m.angle_min, m.angle_increment, 1. + .1 * i)
        self.assertTrue(stable.ready(1.95))
        # Actual displacement must still break the stable window.
        m = scan(2., 718, displacement=.25)
        stable.update(m.ranges, m.angle_min, m.angle_increment, 2.)
        self.assertFalse(stable.ready(2.))

    def test_invalid_zero_returns_are_not_stationary_evidence(self):
        stable = ScanStability()
        for stamp in (1., 1.2, 1.4, 1.6):
            stable.update(np.zeros(720), 0., .01, stamp)
        self.assertFalse(stable.ready(1.6))

    def test_slow_continued_movement_does_not_accumulate_stillness(self):
        stable = ScanStability()
        for i in range(12):
            m = scan(1. + .1*i, displacement=.025*i)
            stable.update(m.ranges, m.angle_min, m.angle_increment, 1. + .1*i)
        self.assertFalse(stable.ready(2.15))


def guard_harness(require_map_match=False):
    now = [10.]
    params = dict(map_frame='map', base_frame='base_footprint', scan_topic='/scan_raw')
    params['localization.require_map_match'] = require_map_match
    node = Mock()
    node.paused = True
    node.declare_parameter.side_effect = lambda key, val: params.setdefault(key, val)
    node.get_parameter.side_effect = lambda key: SimpleNamespace(value=params[key])
    node.has_parameter.side_effect = lambda key: key in params
    node.get_clock.return_value.now.side_effect = lambda: Time(seconds=now[0])
    node.create_publisher.side_effect = lambda *args, **kwargs: Mock()
    guard = LocalizationGuard(node, Mock(), Mock(), on_delay=Mock())
    guard.matcher = Mock()
    guard.matcher.score.return_value = .9
    return guard, now


class QueueTests(TestCase):
    def test_nav_start_accepts_aligned_pose_without_44_percent_score_gate(self):
        guard, now = guard_harness()
        t = TransformStamped(); t.transform.rotation.w = 1.
        guard.tf.lookup_transform.return_value = t
        guard.matcher.score.return_value = .44
        for i in range(10):
            now[0] = 10. + .1*i
            guard.on_scan(scan(now[0] - .1)); guard.update()
        n = harness(); n.running = False; n.guard = guard
        n.pose = np.array([1., 2., .3])
        n.traj = Trajectory('figure8', 1., 60., 'tangent', 3.)
        n.duration = 1.; n.ref_path_pub = Mock(); n.act_path_pub = Mock()
        with TemporaryDirectory() as log_dir:
            params = {'pose_timeout': .5, 'traj.ramp': 3., 'map_frame': 'map',
                      'log_dir': log_dir, 'run_name': 'test', 'controller': 'smc'}
            n.g = params.__getitem__
            accepted, reason = n.start()
            self.assertTrue(accepted, reason)
            self.assertTrue(n.running)
            guard.matcher.score.assert_not_called()
            n.cmd_pub.publish.assert_not_called()  # no motors or ROS graph in this test
            n.stop('test complete')

    def test_default_never_scores_or_searches_and_accepts_fresh_scan_tf(self):
        guard, now = guard_harness()
        t = TransformStamped(); t.transform.rotation.w = 1.
        guard.tf.lookup_transform.return_value = t
        guard.matcher.score.return_value = .44
        for i in range(10):
            now[0] = 10. + .1*i
            guard.on_scan(scan(now[0] - .1))
            guard.update()
        self.assertTrue(guard.ready())
        guard.matcher.score.assert_not_called()
        guard.on_fault.assert_not_called()
        status = guard.status.publish.call_args.args[0].data
        self.assertIn('map-score gate=off', status)
        self.assertNotIn('match=', status)
        guard.recover()
        self.assertIsNone(guard.worker)
        guard.initialpose_pub.publish.assert_not_called()
        # Missing TF and unusable scans still stop the controller.
        now[0] += .6
        guard.tf.lookup_transform.side_effect = TransformException('no TF')
        guard.on_scan(scan(now[0] - .1)); guard.update()
        self.assertFalse(guard.ready())
        guard.tf.lookup_transform.side_effect = None
        for i in range(8):
            now[0] += .1
            m = scan(now[0] - .1); m.ranges = [float('inf')] * len(m.ranges)
            guard.on_scan(m); guard.update()
        self.assertFalse(guard.ready())
        self.assertIn('usable lidar', guard.reason)

    def test_manual_pose_requires_new_data_and_settling_not_map_agreement(self):
        guard, now = guard_harness()
        t = TransformStamped(); t.transform.rotation.w = 1.
        guard.tf.lookup_transform.return_value = t
        guard.on_initialpose(None)
        guard.on_scan(scan(now[0] - .1)); guard.update()
        self.assertFalse(guard.ready())
        for i in range(1, 36):
            now[0] = 10. + .1*i
            guard.on_scan(scan(now[0] - .1)); guard.update()
        self.assertTrue(guard.ready())
        guard.matcher.score.assert_not_called()
        guard.initialpose_pub.publish.assert_not_called()

    def test_tf_lags_latest_scan_but_older_scan_is_validated_without_starvation(self):
        guard, now = guard_harness()
        def tf_lookup(target, source, stamp):
            if stamp.nanoseconds * 1e-9 > now[0] - .15:
                raise TransformException('TF arrives 150ms late')
            t = TransformStamped(); t.transform.rotation.w = 1.
            return t
        guard.tf.lookup_transform.side_effect = tf_lookup
        for i in range(12):
            now[0] = 10. + .1*i
            guard.on_scan(scan(now[0] - .1, count=718 + i % 7))
            guard.update()
        self.assertTrue(guard.ready())
        self.assertTrue(guard.stationary())
        self.assertAlmostEqual(guard.health.scan_time, now[0] - .2, places=6)
        self.assertIsNotNone(guard.validated_transform)
        # Sensor loss remains a stop condition.
        now[0] += .6
        guard.update()
        self.assertFalse(guard.ready())
        self.assertFalse(guard.stationary())

    def test_real_mismatch_can_start_search_before_stillness_gate(self):
        guard, now = guard_harness(require_map_match=True)
        guard.on_scan(scan(now[0] - .1))
        guard.health.scan(.2, now[0] - .2)
        guard.health.scan(.2, now[0] - .1)
        guard.worker = Mock()
        completed = Future(); completed.set_result((None, 'ambiguous'))
        guard.worker.submit.return_value = completed
        self.assertFalse(guard.stationary())
        try:
            guard.recover()
            self.assertIsNotNone(guard.search)
            guard.search.result(timeout=2)
            guard.initialpose_pub.publish.assert_not_called()
        finally:
            guard.close()

    def test_tf_delay_with_good_map_match_never_triggers_global_search(self):
        guard, now = guard_harness(require_map_match=True)
        guard.health.scan(.65, now[0] - 1.)
        guard.on_scan(scan(now[0] - .1))
        self.assertFalse(guard.ready())  # stale TF, not a spatial mismatch
        guard.recover()
        self.assertIsNone(guard.search)
        self.assertIsNone(guard.worker)

    def test_running_search_is_retained_until_done_not_replaced_by_new_worker(self):
        guard, now = guard_harness(require_map_match=True)
        guard.on_scan(scan(now[0] - .1))
        guard.health.scan(.2, now[0] - .2)
        guard.health.scan(.2, now[0] - .1)
        running = Future(); running.set_running_or_notify_cancel()
        worker = Mock(); guard.worker = worker; guard.search = running
        guard.cancel_recovery(); guard.cancel_recovery()
        self.assertIs(guard.search, running)
        self.assertTrue(guard.search_obsolete)
        guard.recover()
        worker.submit.assert_not_called()
        worker.shutdown.assert_not_called()
        running.set_result((np.array([1., 2., .3]), 'old result'))
        guard.recover()
        self.assertIsNone(guard.search)
        guard.initialpose_pub.publish.assert_not_called()
        guard.close()

    def test_good_current_pose_does_not_wait_for_pending_global_search(self):
        n = harness()
        n.pause('pose jump')
        n.guard.search = Future()  # deliberately never completes
        n.guard.ready.return_value = True
        n.guard.stationary.return_value = True
        n.loop()
        self.assertFalse(n.paused)
        n.guard.cancel_recovery.assert_called_once()
        n.guard.recover.assert_not_called()
