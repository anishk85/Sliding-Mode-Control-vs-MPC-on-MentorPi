#!/usr/bin/env python3
"""Fake robot world for testing smc_nav without hardware (laptop, private ROS domain).
Robot = validated plant model (delays, lag, gains, skid). Publishes TF map->base_footprint (50 Hz) and
LaserScan /scan_raw (10 Hz, frame base_footprint) rendering circular obstacles. Scripted events.
usage: python3 fake_world.py [--person S] [--person2 S] [--push T dx dy dth] [--start-after 3]
  --person S : put a 0.2 m person ON the figure-8 at arc length S (m) from start
"""
import argparse
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

sys.path.insert(0, __file__.rsplit('/test/', 1)[0])
from smc_controller.local_planner import RefPath  # noqa: E402
from smc_controller.smc_law import rot  # noqa: E402
from smc_controller.trajectory import Trajectory  # noqa: E402

DT = 0.02
M = dict(vd=.16, vt=.05, vg=.87, wd=.08, wt=.25, wg=.95, skid=-.17)


def path_like_node(origin, size=1.0, period=60.0, laps=2.0, ramp=3.0):
    tr = Trajectory('figure8', size, period, 'tangent', ramp)
    pd0, _ = tr.sample(ramp + 0.5); dth = origin[2] - pd0[2]; R = rot(dth); p00 = tr.sample(0.0)[0]
    xy = [origin[:2] + (R @ (tr.sample(t)[0] - p00))[:2] for t in np.arange(0, laps * period + ramp, DT)]
    return RefPath(np.array(xy), np.ones(len(xy)))


class World(Node):
    def __init__(self, a):
        super().__init__('fake_world')
        self.p = np.array([0.0, 0.0, 0.3])
        self.hv, self.hw = [0.0] * int(M['vd'] / DT), [0.0] * int(M['wd'] / DT)
        self.fv = self.fw = 0.0; self.u = np.zeros(2); self.t = 0.0; self.started = None
        gp = path_like_node(self.p)
        self.obst = [np.array(gp.frenet_xy(s, 0.0), float) for s in (a.person or [])]
        self.push = a.push
        self.br = TransformBroadcaster(self)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_raw', 5)
        self.create_subscription(Twist, '/controller/cmd_vel', lambda m: setattr(self, 'u', np.array([m.linear.x, m.angular.z])), 10)
        self.create_timer(DT, self.step); self.create_timer(0.1, self.scan)
        self.cli = self.create_client(Trigger, '/smc_nav/start'); self.start_after = a.start_after
        self.min_clear = np.inf
        print('obstacles at', [np.round(o, 2).tolist() for o in self.obst], flush=True)

    def step(self):
        self.t += DT
        if self.started is None and self.t > self.start_after and self.cli.service_is_ready():
            self.cli.call_async(Trigger.Request()); self.started = self.t; print(f'[world] start sent t={self.t:.1f}', flush=True)
        if self.push and self.started and abs(self.t - self.started - self.push[0]) < DT / 2:
            c, s = math.cos(self.p[2]), math.sin(self.p[2])
            self.p[0] += c * self.push[1] - s * self.push[2]; self.p[1] += s * self.push[1] + c * self.push[2]
            self.p[2] += self.push[3]; self.fv = self.fw = 0.0
            print(f'[world] PUSH at t={self.t - self.started:.1f}s -> robot {np.round(self.p, 2).tolist()}', flush=True)
        self.hv.append(self.u[0]); self.hw.append(self.u[1])
        av, aw = math.exp(-DT / M['vt']), math.exp(-DT / M['wt'])
        self.fv = av * self.fv + (1 - av) * self.hv.pop(0); self.fw = aw * self.fw + (1 - aw) * self.hw.pop(0)
        v, w = M['vg'] * self.fv, M['wg'] * self.fw; vy = M['skid'] * v * w
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        self.p += np.array([c * v - s * vy, s * v + c * vy, w]) * DT
        for o in self.obst:
            d = math.hypot(o[0] - self.p[0], o[1] - self.p[1]) - 0.2
            self.min_clear = min(self.min_clear, d)
            if d < 0.12:
                print(f'[world] !!! COLLISION robot-person gap {d:.2f} m', flush=True)
        tf = TransformStamped(); tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = float(self.p[0]), float(self.p[1])
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.p[2] / 2), math.cos(self.p[2] / 2)
        self.br.sendTransform(tf)

    def scan(self):
        n = 360; ang = np.linspace(-math.pi, math.pi, n, endpoint=False); rng = np.full(n, np.inf)
        for o in self.obst:
            dx, dy = o[0] - self.p[0], o[1] - self.p[1]
            for i, a in enumerate(ang):
                ux, uy = math.cos(self.p[2] + a), math.sin(self.p[2] + a)
                b = dx * ux + dy * uy; cc = dx * dx + dy * dy - 0.04
                disc = b * b - cc
                if disc >= 0 and b > 0:
                    rng[i] = min(rng[i], b - math.sqrt(disc))
        m = LaserScan(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'base_footprint'
        m.angle_min, m.angle_increment, m.range_min, m.range_max = -math.pi, 2 * math.pi / n, 0.05, 12.0
        m.ranges = [float(r) if np.isfinite(r) else float('inf') for r in rng]
        self.scan_pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--person', type=float, action='append')
    ap.add_argument('--push', type=float, nargs=4)
    ap.add_argument('--start-after', type=float, default=3.0)
    a = ap.parse_args()
    rclpy.init(); w = World(a)
    try:
        rclpy.spin(w)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'[world] min robot-person clearance {w.min_clear:.2f} m', flush=True)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
