"""Fresh scan/TF checks, frozen-map obstacles, and optional custom map matching."""
import math
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformException

from .localization import LocalizationHealth, MapMatcher, ScanStability


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocalizationGuard:
    def __init__(self, node, tf, on_fault, on_delay=None):
        self.node, self.tf, self.on_fault = node, tf, on_fault
        self.on_delay = on_delay or on_fault
        for name, default in [('localization.require_map_match', False),
                              ('localization.min_score', 0.55), ('localization.settle', 0.4),
                              ('localization.scan_timeout', 0.5), ('localization.wall_tolerance', 0.20)]:
            node.declare_parameter(name, default)
        g = lambda key: node.get_parameter('localization.' + key).value
        self.health = LocalizationHealth(g('min_score'), g('settle'), g('scan_timeout'),
                                         require_map_match=g('require_map_match'))
        self.tolerance = g('wall_tolerance')
        self.matcher = None
        self.scan = None
        self.pending = deque(maxlen=20)
        self.validated_scan = self.validated_transform = None
        self.processed_stamp = None
        self.tf_error = 'waiting for scan TF'
        self.map_frame = node.get_parameter('map_frame').value
        self.base_frame = node.get_parameter('base_frame').value
        self.worker = None; self.search = None
        self.search_obsolete = False
        self.next_search = 0.0; self.resume_after = 0.0
        self.motion = ScanStability(timeout=self.health.timeout)
        self.last_report = 0.0
        self.initialpose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.status = node.create_publisher(String, '~/localization', 10)
        node.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        scan_topic = node.get_parameter('scan_topic').value if node.has_parameter('scan_topic') else '/scan_raw'
        node.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        node.create_timer(0.1, self.update)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        self.scan = msg
        self.pending.append(msg)
        self.motion.update(msg.ranges, msg.angle_min, msg.angle_increment,
                           Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                           max(0.15, msg.range_min), min(8.0, msg.range_max))

    def on_map(self, msg):
        # Cache the first frozen map. Live submaps must never become evidence
        # that a wrong pose is correct. Reload controllers when changing maps.
        if self.matcher is not None:
            return
        if msg.header.frame_id != self.map_frame:
            return
        o = msg.info.origin
        try:
            self.matcher = MapMatcher(np.asarray(msg.data).reshape(msg.info.height, msg.info.width),
                                      msg.info.resolution, [o.position.x, o.position.y, yaw(o.orientation)])
        except ValueError as e:
            self.node.get_logger().warning(str(e))

    def on_initialpose(self, _):
        self.cancel_recovery()  # an old search must not overwrite the operator's new pose
        self.health.invalidate('2D Pose Estimate: waiting for relocalization')
        # Reject scans acquired before the requested localization reset.
        self.health.scan_time = self.now()
        self.resume_after = self.now() + 3.0
        self.next_search = self.now() + 4.0
        self.on_fault(self.health.reason)

    def pose(self, raw, stamp):
        if self.health.pose(raw, stamp.nanoseconds * 1e-9):
            self.on_fault(self.health.reason)
            return True
        return False

    def ready(self):
        return self.matcher is not None and self.health.ready(self.now()) and self.now() >= self.resume_after

    @property
    def reason(self):
        return 'waiting for frozen /map' if self.matcher is None else self.health.reason

    def scan_points(self):
        m = self.scan
        if m is None or not 0 <= self.now() - Time.from_msg(m.header.stamp).nanoseconds * 1e-9 <= self.health.timeout:
            return None
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > max(0.15, m.range_min)) & (r < min(8.0, m.range_max))
        return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]

    def map_obstacles(self, center, radius):
        if self.matcher is None:
            return np.zeros((0, 2))
        points = self.matcher.obstacles
        return points[np.linalg.norm(points - np.asarray(center), axis=1) < radius]

    def recover(self):
        """Called ONLY while nav is holding zero: automatic map search/reset."""
        if not self.health.require_map_match:
            # Trust Cartographer's pose, including the operator's initial pose.
            # No custom score-triggered hold, search or automatic pose reset.
            self.cancel_recovery()
            return
        if self.matcher is None:
            return
        # Cartographer may already have recovered. Never wait for or apply an
        # obsolete global search when current scans validate the current pose.
        if self.ready():
            self.cancel_recovery()
            return
        points = self.scan_points()
        if self.search is not None:
            if not self.search.done():
                return
            if self.search_obsolete:
                self.search = None; self.search_obsolete = False
                return
            if not self.stationary():
                return
            try:
                pose, why = self.search.result()
            except Exception as e:
                pose, why = None, f'global localization search failed: {e}'
            self.search = None
            self.next_search = self.now() + 0.75
            self.node.get_logger().info(why)
            if pose is None or points is None:
                return
            # Recheck with a NEW scan: a candidate from while being carried
            # must not reset localization once the robot has moved again.
            if len(points) < 60 or self.matcher.score(self.matcher.transform(points, pose)) < 0.70:
                return
            try:
                t = self.tf.lookup_transform(self.base_frame, self.scan.header.frame_id, Time())
            except TransformException:
                return
            byaw = pose[2] - yaw(t.transform.rotation)
            c, s = math.cos(byaw), math.sin(byaw)
            off = t.transform.translation
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = self.map_frame; msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(pose[0] - c * off.x + s * off.y)
            msg.pose.pose.position.y = float(pose[1] - s * off.x - c * off.y)
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(byaw / 2), math.cos(byaw / 2)
            self.on_initialpose(msg)  # invalidate immediately, before DDS delivery
            self.initialpose_pub.publish(msg)
            self.node.get_logger().info('AUTO RELOCALIZE: resetting Cartographer on saved map; holding until scans agree')
        elif (self.health.needs_search(self.now()) and self.now() >= self.next_search
              and points is not None and len(points) >= 60):
            if self.worker is None:
                # Keep CPU-heavy map search outside the ROS control process.
                # spawn avoids inheriting ROS/DDS threads and their locks.
                self.worker = ProcessPoolExecutor(max_workers=1, mp_context=get_context('spawn'))
            self.search_obsolete = False
            self.search = self.worker.submit(self.matcher.relocalize, points.copy())
            self.node.get_logger().info('AUTO RELOCALIZE: searching saved map (motors held at zero)')

    def cancel_recovery(self):
        if self.search is not None:
            # A running future cannot be cancelled. Retain it until completion:
            # dropping it and creating another executor causes runaway workers.
            self.search_obsolete = True
            if self.search.cancel() or self.search.done():
                self.search = None; self.search_obsolete = False

    def close(self):
        self.cancel_recovery()
        if self.worker is not None:
            self.worker.shutdown(wait=False, cancel_futures=True)
            self.worker = None

    def stationary(self):
        return self.motion.ready(self.now())

    def update(self):
        # A fresh scan often arrives BEFORE Cartographer's corresponding TF.
        # Retain pending scans, then use the newest one for which exact-time TF
        # exists. Looking only at self.scan can starve this check indefinitely.
        now = self.now()
        while self.pending and now - Time.from_msg(self.pending[0].header.stamp).nanoseconds * 1e-9 > self.health.timeout:
            self.pending.popleft()
        candidates = reversed(self.pending) if self.matcher is not None else []
        for m in candidates:
            stamp = Time.from_msg(m.header.stamp)
            age = now - stamp.nanoseconds * 1e-9
            if self.processed_stamp is not None and stamp.nanoseconds <= self.processed_stamp:
                break
            if not 0 <= age <= self.health.timeout:
                continue
            try:
                t = self.tf.lookup_transform(self.map_frame, m.header.frame_id, stamp)
            except TransformException as e:
                self.tf_error = str(e).split('\n')[0][:140]
                continue
            self.tf_error = ''
            self.processed_stamp = stamp.nanoseconds
            self.validated_scan, self.validated_transform = m, t
            ranges = np.asarray(m.ranges, float)
            ok = np.isfinite(ranges) & (ranges > max(0.15, m.range_min)) & (ranges < min(8.0, m.range_max))
            inds = np.flatnonzero(ok)
            usable = len(inds) >= 30
            score = None
            if self.health.require_map_match and usable:
                inds = inds[::max(1, int(math.ceil(len(inds) / 240)))]
                a = m.angle_min + inds * m.angle_increment + yaw(t.transform.rotation)
                pts = np.c_[t.transform.translation.x + ranges[inds] * np.cos(a),
                            t.transform.translation.y + ranges[inds] * np.sin(a)]
                score = self.matcher.score(pts, self.tolerance)
            self.health.scan(score, stamp.nanoseconds * 1e-9, valid=usable)
            break
        ready = self.ready()
        age = float('inf') if self.health.scan_time is None else now - self.health.scan_time
        status = ('OK' if ready else 'HOLD: ' + self.reason)
        if self.health.require_map_match:
            score = 'n/a' if self.health.last_score is None else f'{self.health.last_score:.0%}'
            status += f' | match={score}'
        else:
            status += ' | pose=Cartographer, map-score gate=off'
        status += f', validated_scan_age={age:.2f}s, stable={self.stationary()}, search={self.search is not None}'
        if self.tf_error:
            status += f', TF={self.tf_error}'
        self.status.publish(String(data=status))
        if getattr(self.node, 'paused', False) and now - self.last_report >= 2.0:
            self.last_report = now
            self.node.get_logger().info('RECOVERY: ' + status)
        if not ready:
            if self.health.needs_search(now):
                self.on_fault(self.reason)
            else:
                self.on_delay(self.reason)
