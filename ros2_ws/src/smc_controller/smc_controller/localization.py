"""Map/scan consistency checks, independent of ROS and of commanded odometry."""
import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt


class MapMatcher:
    def __init__(self, cells, resolution, origin):
        self.cells = np.asarray(cells)
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, float)  # x, y, yaw
        occupied = self.cells >= 65
        if not occupied.any():
            raise ValueError('map has no occupied cells')
        self.distance = distance_transform_edt(~occupied) * resolution
        # Include unknown-space boundaries in recovery planning, so a route to
        # the old checkpoint cannot shortcut through unmapped space or walls.
        free = (self.cells >= 0) & (self.cells < 35)
        boundary = ~free & binary_dilation(free)
        y, x = np.nonzero(boundary)
        local = np.c_[(x + 0.5) * resolution, (y + 0.5) * resolution]
        self.obstacles = self.transform(local, self.origin)

    def transform(self, points, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return np.asarray(points) @ np.array([[c, s], [-s, c]]) + pose[:2]

    def _scores(self, points, poses):
        """Vectorized likelihood field in map-grid coordinates; bounded memory."""
        out = []
        h, w = self.cells.shape
        for chunk in np.array_split(poses, max(1, math.ceil(len(poses) / 256))):
            c, s = np.cos(chunk[:, 2, None]), np.sin(chunk[:, 2, None])
            x = np.floor((chunk[:, 0, None] + c * points[:, 0] - s * points[:, 1]) / self.resolution).astype(int)
            y = np.floor((chunk[:, 1, None] + s * points[:, 0] + c * points[:, 1]) / self.resolution).astype(int)
            valid = (x >= 0) & (x < w) & (y >= 0) & (y < h)
            xc, yc = np.clip(x, 0, w - 1), np.clip(y, 0, h - 1)
            valid &= self.cells[yc, xc] >= 0
            likelihood = np.exp(-0.5 * (self.distance[yc, xc] / 0.18) ** 2) * valid
            cx = np.floor(chunk[:, 0] / self.resolution).astype(int)
            cy = np.floor(chunk[:, 1] / self.resolution).astype(int)
            center_ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
            cx, cy = np.clip(cx, 0, w - 1), np.clip(cy, 0, h - 1)
            center_ok &= (self.cells[cy, cx] >= 0) & (self.cells[cy, cx] < 35) & (self.distance[cy, cx] > 0.18)
            out.extend(np.where(center_ok, likelihood.mean(axis=1), -1.0))
        return np.asarray(out)

    @staticmethod
    def _distinct(a, b):
        angle = abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2])))
        return np.linalg.norm(a[:2] - b[:2]) > 0.6 or angle > 0.4

    def relocalize(self, scan_points, min_score=0.65, min_margin=0.07):
        """Stationary, coarse-to-fine GLOBAL scan matching. Never guesses ties.

        Returns (map->laser pose or None, explanation). Call off the control
        thread; the robot must remain stopped throughout this search.
        """
        points = np.asarray(scan_points, float)
        if len(points) < 60 or not np.isfinite(points).all():
            return None, 'not enough valid laser returns for global localization'
        points = points[::max(1, math.ceil(len(points) / 180))]
        h, w = self.cells.shape
        xs = np.arange(0.15, w * self.resolution, 0.30)
        ys = np.arange(0.15, h * self.resolution, 0.30)
        xx, yy = np.meshgrid(xs, ys)
        xy = np.c_[xx.ravel(), yy.ravel()]
        ij = np.floor(xy / self.resolution).astype(int)
        valid = (self.cells[ij[:, 1], ij[:, 0]] >= 0) & (self.cells[ij[:, 1], ij[:, 0]] < 35)
        valid &= self.distance[ij[:, 1], ij[:, 0]] > 0.18
        xy = xy[valid]
        if not len(xy):
            return None, 'no known free map area to search'
        headings = np.arange(-math.pi, math.pi, math.radians(10))
        poses = np.c_[np.repeat(xy, len(headings), axis=0), np.tile(headings, len(xy))]
        scores = self._scores(points[::3], poses)
        # Keep multiple separated hypotheses, including other rooms/headings,
        # so a high score alone cannot select an ambiguous repeated corridor.
        seeds = []
        for i in np.argsort(scores)[::-1]:
            if scores[i] < 0.2 or len(seeds) >= 12:
                break
            if all(self._distinct(poses[i], p) for p in seeds):
                seeds.append(poses[i])
        refined = []
        dx, dy, da = np.meshgrid(np.arange(-0.20, 0.201, 0.05), np.arange(-0.20, 0.201, 0.05),
                                 np.radians(np.arange(-10, 10.1, 2)), indexing='ij')
        offsets = np.c_[dx.ravel(), dy.ravel(), da.ravel()]
        for seed in seeds:
            candidates = seed + offsets
            likelihood = self._scores(points, candidates)
            i = int(np.argmax(likelihood))
            refined.append((float(likelihood[i]), candidates[i]))
        if not refined:
            return None, 'no matching map location'
        refined.sort(key=lambda item: item[0], reverse=True)
        best, pose = refined[0]
        runner = max((s for s, p in refined[1:] if self._distinct(pose, p)), default=0.0)
        if best < min_score or best - runner < min_margin:
            return None, f'ambiguous map match: best={best:.2f}, alternative={runner:.2f}'
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        world = np.array([self.origin[0] + c * pose[0] - s * pose[1],
                          self.origin[1] + s * pose[0] + c * pose[1], pose[2] + self.origin[2]])
        return world, f'global match={best:.2f}, alternative={runner:.2f}'

    def score(self, points, tolerance=0.20):
        """Fraction of scan endpoints supported by known, nearby map walls.

        Unknown/out-of-map endpoints count against the score. Dynamic obstacles
        may disagree, so callers require a majority, not every ray, to match.
        """
        points = np.asarray(points, float).reshape(-1, 2)
        if not len(points):
            return 0.0
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        local = (points - self.origin[:2]) @ np.array([[c, -s], [s, c]])
        ij = np.floor(local / self.resolution).astype(int)
        x, y = ij.T
        h, w = self.cells.shape
        inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        supported = np.zeros(len(points), bool)
        supported[inside] = ((self.cells[y[inside], x[inside]] >= 0)
                             & (self.distance[y[inside], x[inside]] <= tolerance))
        return float(supported.mean())


class ScanStability:
    """Compare the same angular sectors, not the driver's variable array indices."""
    def __init__(self, settle=0.4, tolerance=0.04, timeout=0.5, bins=180):
        self.settle, self.tolerance, self.timeout, self.bins = settle, tolerance, timeout, bins
        self.anchor = None
        self.since = self.stamp = None

    def update(self, ranges, angle_min, angle_increment, stamp, range_min=0.15, range_max=8.0):
        if self.stamp is not None and stamp <= self.stamp:
            return
        ranges = np.asarray(ranges, float)
        angles = angle_min + np.arange(len(ranges)) * angle_increment
        valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
        sectors = np.full(self.bins, np.inf)
        indices = np.floor(np.mod(angles[valid], 2 * math.pi) * self.bins / (2 * math.pi)).astype(int)
        np.minimum.at(sectors, indices % self.bins, ranges[valid])
        enough = np.isfinite(sectors).sum() >= 30
        same = False
        if self.anchor is not None and self.stamp is not None and stamp - self.stamp <= self.timeout:
            common = np.isfinite(sectors) & np.isfinite(self.anchor)
            same = common.sum() >= 30 and np.median(np.abs(sectors[common] - self.anchor[common])) < self.tolerance
        if not enough:
            self.anchor = None; self.since = None
        elif not same:
            self.anchor = sectors; self.since = stamp
        self.stamp = stamp

    def ready(self, now):
        return (self.since is not None and self.stamp is not None
                and 0 <= now - self.stamp <= self.timeout
                and self.stamp - self.since >= self.settle)


class LocalizationHealth:
    """Require fresh usable scan/TF data; custom map scoring is opt-in only."""
    def __init__(self, min_score=0.55, settle=0.4, timeout=0.5, require_map_match=False):
        self.min_score, self.settle, self.timeout = min_score, settle, timeout
        self.require_map_match = require_map_match
        self.good_since = self.scan_time = None
        self.last_pose = self.last_pose_time = None
        self.reason = 'waiting for fresh lidar and scan-time TF'
        self.last_score = None
        self.bad_scans = 0

    def invalidate(self, reason):
        self.good_since = None
        self.reason = reason

    def pose(self, pose, stamp):
        pose = np.asarray(pose, float)
        if not np.isfinite(pose).all():
            self.invalidate('invalid localization pose')
            return True
        if self.last_pose_time is not None and stamp == self.last_pose_time:
            return False
        jumped = False
        if self.last_pose_time is not None:
            dt = stamp - self.last_pose_time
            d = np.linalg.norm(pose[:2] - self.last_pose[:2])
            angle = abs(math.atan2(math.sin(pose[2] - self.last_pose[2]),
                                   math.cos(pose[2] - self.last_pose[2])))
            jumped = dt < 0 or d > 0.25 + 0.5 * dt or angle > 0.6 + 1.2 * dt
            if dt > self.timeout:
                self.invalidate('pose updates delayed')
            if jumped:
                self.invalidate('pose jump; validate localization before resuming')
        self.last_pose, self.last_pose_time = pose.copy(), stamp
        return jumped

    def scan(self, score, stamp, valid=True):
        if self.scan_time is not None and stamp <= self.scan_time:
            return  # replayed/cached scans cannot establish confidence
        if self.scan_time is not None and stamp - self.scan_time > self.timeout:
            self.invalidate('scan gap')
        self.scan_time = stamp
        self.last_score = score if self.require_map_match else None
        if not valid:
            self.bad_scans = 0
            self.invalidate('not enough usable lidar returns')
        elif self.require_map_match and (score is None or not math.isfinite(score)):
            self.bad_scans = 0
            self.invalidate('invalid map-match measurement')
        elif self.require_map_match and score < self.min_score:
            self.bad_scans += 1
            self.invalidate(f'lidar/map mismatch ({score:.0%} agreement)')
        else:
            self.bad_scans = 0
            if self.good_since is None:
                self.good_since = stamp
            self.reason = (f'lidar/map agreement {score:.0%}; settling' if self.require_map_match
                           else 'fresh lidar and scan-time TF; settling')

    def needs_search(self, now):
        """Only fresh spatial disagreement justifies a global pose search.

        TF/sensor latency is not evidence that the robot moved to another room.
        """
        return (self.require_map_match and self.bad_scans >= 2 and self.scan_time is not None
                and 0 <= now - self.scan_time <= self.timeout
                and self.last_score is not None and self.last_score < self.min_score)

    def ready(self, now):
        if self.scan_time is None or not 0 <= now - self.scan_time <= self.timeout:
            self.invalidate('no fresh validated lidar scan')
            return False
        return self.good_since is not None and self.scan_time - self.good_since >= self.settle
