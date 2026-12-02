"""Regression tests for pickup recovery; no ROS graph or motor commands."""
import math
import unittest

import numpy as np

from smc_controller.localization import LocalizationHealth, MapMatcher
from smc_controller.local_planner import AStarRejoin, RefPath


def room():
    cells = np.zeros((120, 180), dtype=int)
    cells[:2, :] = cells[-2:, :] = 100
    cells[:, :2] = cells[:, -2:] = 100
    cells[:70, 110:113] = 100
    cells[70:90, 40:60] = 100
    cells[95:100, 135:170] = 100
    return cells


def scan_from(cells, pose, resolution=0.05):
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    distances = np.arange(0.15, 8.0, 0.025)
    hits = []
    for a in angles:
        x = pose[0] + distances * np.cos(a + pose[2])
        y = pose[1] + distances * np.sin(a + pose[2])
        i, j = np.floor(x / resolution).astype(int), np.floor(y / resolution).astype(int)
        valid = (i >= 0) & (i < cells.shape[1]) & (j >= 0) & (j < cells.shape[0])
        idx = np.flatnonzero(valid)
        occupied = idx[cells[j[idx], i[idx]] >= 65]
        if len(occupied):
            r = distances[occupied[0]]
            hits.append([r * np.cos(a), r * np.sin(a)])
    return np.asarray(hits)


class MapTests(unittest.TestCase):
    def test_match_disagrees_after_pickup_even_if_tf_is_fresh(self):
        cells = room()
        matcher = MapMatcher(cells, 0.05, [0, 0, 0])
        pose = np.array([2.1, 1.7, 0.3])
        scan = scan_from(cells, pose)
        self.assertGreater(matcher.score(matcher.transform(scan, pose)), 0.95)
        self.assertLess(matcher.score(matcher.transform(scan, pose + [1.2, 0.8, 0.5])), 0.55)

    def test_global_search_recovers_translated_rotated_pose(self):
        cells = room()
        matcher = MapMatcher(cells, 0.05, [0, 0, 0])
        truth = np.array([2.1, 1.7, 0.3])
        pose, reason = matcher.relocalize(scan_from(cells, truth))
        self.assertIsNotNone(pose, reason)
        self.assertLess(np.linalg.norm(pose[:2] - truth[:2]), 0.12)
        self.assertLess(abs(math.atan2(math.sin(pose[2] - truth[2]), math.cos(pose[2] - truth[2]))), 0.07)

    def test_symmetric_room_does_not_guess(self):
        cells = np.zeros((100, 100), int)
        cells[:2, :] = cells[-2:, :] = cells[:, :2] = cells[:, -2:] = 100
        matcher = MapMatcher(cells, 0.05, [0, 0, 0])
        pose, reason = matcher.relocalize(scan_from(cells, [2.5, 2.5, 0.0]))
        self.assertIsNone(pose, reason)
        self.assertIn('ambiguous', reason)

    def test_rotated_origin_and_unknown_cells(self):
        cells = np.zeros((10, 10), int); cells[4, 3] = 100; cells[4, 4] = -1
        matcher = MapMatcher(cells, 0.1, [2, 3, math.pi / 2])
        self.assertEqual(matcher.score([[2 - 0.45, 3 + 0.35]]), 1.0)
        self.assertEqual(matcher.score([[2 - 0.45, 3 + 0.45], [100, 100]]), 0.0)


class HealthTests(unittest.TestCase):
    def test_default_ignores_map_score_but_still_requires_fresh_usable_scans(self):
        h = LocalizationHealth()
        for stamp in np.arange(1., 2., .1):
            h.scan(.44, float(stamp))
        self.assertTrue(h.ready(1.95))
        self.assertFalse(h.needs_search(1.95))
        self.assertIsNone(h.last_score)
        h.scan(.0, 2.)
        self.assertTrue(h.ready(2.))
        h.scan(None, 2.1, valid=False)
        self.assertFalse(h.ready(2.1))
        self.assertIn('usable lidar', h.reason)
        h.scan(None, 2.1)  # replay cannot replace unusable evidence
        self.assertFalse(h.ready(2.1))
        for stamp in np.arange(2.2, 3., .1):
            h.scan(None, float(stamp))
        self.assertTrue(h.ready(3.))
        self.assertFalse(h.ready(3.6))

    def test_delayed_unchanged_pose_is_not_a_spatial_jump(self):
        h = LocalizationHealth()
        h.pose([1., 2., .3], 1.)
        self.assertFalse(h.pose([1.01, 2., .3], 1.7))
        self.assertFalse(h.needs_search(1.7))

    def test_settle_replay_gap_and_fresh_but_wrong_pose(self):
        h = LocalizationHealth(settle=0.9, require_map_match=True)
        for stamp in np.arange(1, 2.2, 0.1):
            h.scan(0.9, float(stamp))
        self.assertTrue(h.ready(2.25))
        h.scan(0.1, 2.3)
        self.assertFalse(h.ready(2.3))
        h.scan(0.99, 2.3)  # cached scan cannot turn bad evidence into good
        self.assertFalse(h.ready(2.3))
        h.scan(0.9, 2.4)
        self.assertFalse(h.ready(3.0))  # no new scans

    def test_jump_detected_before_pose_smoothing(self):
        h = LocalizationHealth()
        self.assertFalse(h.pose([0, 0, math.pi - 0.01], 1.0))
        self.assertFalse(h.pose([0.01, 0, -math.pi + 0.01], 1.1))
        self.assertTrue(h.pose([1.0, 1.0, 0], 1.2))
        self.assertIsNone(h.good_since)


class CheckpointTests(unittest.TestCase):
    def setUp(self):
        self.path = RefPath(np.c_[np.linspace(0, 4, 201), np.zeros(201)], np.full(201, 0.1))
        self.planner = AStarRejoin()

    def test_pickup_returns_to_exact_saved_point_not_further_ahead(self):
        original = self.path.x.copy()
        for y in (0.4, 1.1, 3.0):
            route, sj = self.planner.plan(self.path, [1.0, y, 1], 1.0, np.zeros((0, 2)), exact_join=True)
            self.assertIsNotNone(route)
            self.assertEqual(sj, 1.0)
        np.testing.assert_array_equal(self.path.x, original)

    def test_blocked_checkpoint_waits_instead_of_skipping(self):
        route, sj = self.planner.plan(self.path, [1.0, 1, 0], 1.0, np.array([[1.0, 0]]), exact_join=True)
        self.assertIsNone(route)
        self.assertIsNone(sj)


if __name__ == '__main__':
    unittest.main()
