#!/usr/bin/env python3
"""Odometry/fusion evaluation. Runs ON the robot (inside MentorPi container).
Drives scripted open-loop moves, logs every pose source to CSV, asks you for tape-measured ground truth.

usage: python3 odom_test.py TEST [--speed 0.1]
tests:
  static  - robot still 60 s                 -> drift / IMU bias
  push    - zero cmd 20 s, YOU push+rotate it -> does /odom see motion it did not command?
  line    - forward 1.0 m, back 1.0 m         -> distance scale
  strafe  - left 0.5 m, right 0.5 m          -> is vy measured at all?
  rotate  - +360 deg, -360 deg               -> yaw accuracy (IMU)
  square  - 0.5 m square, forward+turn       -> combined, closure error
Output: ~/anish/telemetry/<test>_<time>.csv  + _summary.json
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt16

SOURCES = {'/odom': 'odom', '/odom_raw': 'odom_raw', '/odom_rf2o': 'rf2o'}
CMD_TOPIC = '/controller/cmd_vel'
BATT_MIN = 7200


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Logger(Node):
    def __init__(self, path):
        super().__init__('odom_test')
        self.lock = threading.Lock()
        self.latest = {}
        self.yaw_unwrapped = {}
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'src', 'x', 'y', 'yaw', 'vx', 'vy', 'wz', 'seg'])
        self.seg = 'idle'
        self.batt = None
        self.t0 = time.time()
        for topic, name in SOURCES.items():
            self.create_subscription(Odometry, topic, lambda m, n=name: self.on_odom(n, m), qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self.on_batt, 1)
        self.pub = self.create_publisher(Twist, CMD_TOPIC, 10)

    def _row(self, src, x, y, yaw, vx, vy, wz):
        t = time.time() - self.t0
        with self.lock:
            prev = self.yaw_unwrapped.get(src)
            if prev is not None:
                yaw = prev + wrap(yaw - prev)   # unwrap so 360 deg turns are measurable
            self.yaw_unwrapped[src] = yaw
            self.latest[src] = (t, x, y, yaw)
            self.w.writerow([f'{t:.3f}', src, f'{x:.4f}', f'{y:.4f}', f'{yaw:.4f}',
                             f'{vx:.4f}', f'{vy:.4f}', f'{wz:.4f}', self.seg])

    def on_odom(self, name, m):
        p, tw = m.pose.pose, m.twist.twist
        self._row(name, p.position.x, p.position.y, yaw_q(p.orientation), tw.linear.x, tw.linear.y, tw.angular.z)

    def on_imu(self, m):
        self._row('imu', 0.0, 0.0, yaw_q(m.orientation), m.linear_acceleration.x, m.linear_acceleration.y, m.angular_velocity.z)

    def on_cmd(self, m):
        self._row('cmd', 0.0, 0.0, 0.0, m.linear.x, m.linear.y, m.angular.z)

    def on_batt(self, m):
        self.batt = m.data

    def snapshot(self):
        with self.lock:
            return dict(self.latest)

    def send(self, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(t)


def plan(test, v):
    w = 0.5  # rad/s for turns
    turn = (2 * math.pi) / w
    if test == 'static':
        return [('still', 0, 0, 0, 60.0)]
    if test == 'push':
        return [('push_by_hand', 0, 0, 0, 20.0)]
    if test == 'line':
        return [('fwd_1m', v, 0, 0, 1.0 / v), ('back_1m', -v, 0, 0, 1.0 / v)]
    if test == 'strafe':
        return [('left_0.5m', 0, v, 0, 0.5 / v), ('right_0.5m', 0, -v, 0, 0.5 / v)]
    if test == 'rotate':
        return [('ccw_360', 0, 0, w, turn), ('cw_360', 0, 0, -w, turn)]
    if test == 'square':
        segs = []
        for i in range(4):
            segs += [(f'side{i+1}', v, 0, 0, 0.5 / v), (f'turn{i+1}', 0, 0, w, (math.pi / 2) / w)]
        return segs
    sys.exit(f'unknown test {test}')


def rel(a, b):
    """motion from pose a to pose b expressed in a's heading frame: forward, left, dyaw(deg)."""
    dx, dy = b[1] - a[1], b[2] - a[2]
    c, s = math.cos(a[3]), math.sin(a[3])
    return {'fwd_m': round(c * dx + s * dy, 4), 'left_m': round(-s * dx + c * dy, 4),
            'dyaw_deg': round(math.degrees(b[3] - a[3]), 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('test')
    ap.add_argument('--speed', type=float, default=0.1)
    ap.add_argument('--force', action='store_true', help='skip battery check')
    a = ap.parse_args()
    v = min(abs(a.speed), 0.2)

    out = os.path.expanduser('~/anish/telemetry')
    os.makedirs(out, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    base = os.path.join(out, f'{a.test}_{stamp}')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Logger(base + '.csv')
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    summary = {'test': a.test, 'speed': v, 'segments': []}
    try:
        time.sleep(2.0)
        have = sorted(node.snapshot())
        print(f'sources seen: {have}   battery: {node.batt} mV')
        if 'odom' not in have:
            sys.exit('no /odom - is hardware bringup running?')
        if not a.force and (node.batt is None or node.batt < BATT_MIN):
            sys.exit(f'battery {node.batt} mV < {BATT_MIN} - charge first (or --force)')
        summary['battery_mv'] = node.batt
        input(f'\n[{a.test}] robot ON FLOOR, ~1.5 m clear around it. Mark start position (tape). Enter to go...')

        for label, vx, vy, wz, T in plan(a.test, v):
            node.seg = label
            if a.test == 'push':
                print(f'  {label}: NOW push robot ~30 cm forward and rotate it ~90 deg by hand ({T:.0f} s)')
            else:
                print(f'  {label}: vx={vx} vy={vy} wz={wz} for {T:.1f} s')
            s0 = node.snapshot()
            t_end = time.time() + T
            while time.time() < t_end:
                node.send(vx, vy, wz)
                time.sleep(0.05)
            node.seg = label + '_settle'
            for _ in range(30):            # 1.5 s zero, let robot settle
                node.send()
                time.sleep(0.05)
            s1 = node.snapshot()
            seg = {'label': label, 'cmd': [vx, vy, wz, round(T, 2)],
                   'cmd_expected': {'fwd_m': round(vx * T, 3), 'left_m': round(vy * T, 3),
                                    'dyaw_deg': round(math.degrees(wz * T), 1)},
                   'measured': {src: rel(s0[src], s1[src]) for src in s1 if src in s0 and src not in ('cmd',)}}
            print('    ', json.dumps(seg['measured']))
            gt = input('    TAPE ground truth "fwd_cm left_cm yaw_deg" (blank = skip): ').split()
            if len(gt) == 3:
                seg['ground_truth'] = {'fwd_m': float(gt[0]) / 100, 'left_m': float(gt[1]) / 100, 'dyaw_deg': float(gt[2])}
            summary['segments'].append(seg)
    except KeyboardInterrupt:
        print('\ninterrupted')
    finally:
        for _ in range(10):
            node.send()
            time.sleep(0.02)
        node.f.close()
        json.dump(summary, open(base + '_summary.json', 'w'), indent=2)
        print(f'\nsaved {base}.csv and _summary.json')
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
