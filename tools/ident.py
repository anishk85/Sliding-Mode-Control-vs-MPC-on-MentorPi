#!/usr/bin/env python3
"""System identification step test. Runs ON the robot (needs hardware + Cartographer).
Open-loop velocity steps; logs raw TF pose (map->base_footprint), IMU gyro z, commands.
Each move is followed by its reverse, so the robot ends near its start (max ~0.3 m away).
Output: ~/anish/runs/ident_<time>.csv
"""
import csv
import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformListener

# (label, vx, vy, wz, seconds)  - pause 2 s between steps
STEPS = [
    ('rot+', 0, 0, 0.4, 2.0), ('rot-', 0, 0, -0.4, 2.0),
    ('fwd.10', 0.10, 0, 0, 2.5), ('back.10', -0.10, 0, 0, 2.5),
    ('left.10', 0, 0.10, 0, 2.5), ('right.10', 0, -0.10, 0, 2.5),
    ('fwd.20', 0.20, 0, 0, 1.5), ('back.20', -0.20, 0, 0, 1.5),
    ('left.20', 0, 0.20, 0, 1.5), ('right.20', 0, -0.20, 0, 1.5),
]


class Ident(Node):
    def __init__(self):
        super().__init__('ident')
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.gz = 0.0
        self.abort = False
        self.create_subscription(Imu, '/imu', lambda m: setattr(self, 'gz', m.angular_velocity.z), qos_profile_sensor_data)
        self.create_subscription(Empty, '/smc/estop', lambda _: setattr(self, 'abort', True), 10)
        self.pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)

    def pose(self):
        try:
            t = self.buf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Ident()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    out = os.path.expanduser(f"~/anish/runs/ident_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    f = open(out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'label', 'vx', 'vy', 'wz', 'x', 'y', 'th', 'gz'])
    time.sleep(2.0)
    if n.pose() is None:
        print('no TF map->base_footprint: start Cartographer first'); return
    t0 = time.time()
    seq = []
    for s in STEPS:
        seq += [('pause', 0, 0, 0, 2.0), s]
    seq.append(('pause', 0, 0, 0, 2.0))
    try:
        for label, vx, vy, wz, T in seq:
            print(f'{label:9s} vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}  {T}s', flush=True)
            end = time.time() + T
            while time.time() < end:
                if n.abort:
                    raise KeyboardInterrupt
                cmd = Twist()
                cmd.linear.x, cmd.linear.y, cmd.angular.z = float(vx), float(vy), float(wz)
                n.pub.publish(cmd)
                p = n.pose() or (float('nan'),) * 3
                w.writerow([f'{time.time() - t0:.3f}', label, vx, vy, wz, f'{p[0]:.5f}', f'{p[1]:.5f}', f'{p[2]:.5f}', f'{n.gz:.5f}'])
                time.sleep(0.02)
    except KeyboardInterrupt:
        print('ABORTED')
    finally:
        for _ in range(10):
            n.pub.publish(Twist())
            time.sleep(0.02)
        f.close()
        print('saved', out)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
