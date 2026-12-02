#!/usr/bin/env python3
"""Safe teleop for MentorPi (mecanum). Move only while key held; release -> stop. s/space -> stop now."""
import os as _os
# force MentorPi DDS settings regardless of ~/.bashrc (must run before rclpy import)
_os.environ['ROS_DOMAIN_ID'] = '91'
_os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
_os.environ.pop('ROS_LOCALHOST_ONLY', None)
_os.environ.pop('CYCLONEDDS_URI', None)
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

HELP = """
 MentorPi safe teleop   (hold key to move, release = stop)
   w : forward      x : backward
   a : strafe left  d : strafe right
   q : turn left    e : turn right
   s / space : STOP      + / - : speed up / down      Ctrl-C : quit
"""
# key -> (vx, vy, wz) direction
KEYS = {'w': (1, 0, 0), 'x': (-1, 0, 0), 'a': (0, 1, 0), 'd': (0, -1, 0), 'q': (0, 0, 1), 'e': (0, 0, -1)}
LIN, ANG = 0.08, 0.3            # start speed  m/s, rad/s
LIN_MAX, ANG_MAX = 0.25, 1.0    # hard caps
HOLD_TIMEOUT = 0.6              # s without key -> stop (covers terminal key-repeat delay)
RATE = 20.0


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we handle Ctrl-C -> final zero still sends
    node = rclpy.create_node('safe_teleop')
    pub = node.create_publisher(Twist, '/controller/cmd_vel', 10)
    settings = termios.tcgetattr(sys.stdin)
    lin, ang = LIN, ANG
    cmd = (0, 0, 0)
    last_key = 0.0
    stop_until = time.time() + 0.5     # keep sending zeros briefly after any stop
    print(HELP)

    def send(v):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = v[0] * lin, v[1] * lin, v[2] * ang
        pub.publish(t)

    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            r, _, _ = select.select([sys.stdin], [], [], 1.0 / RATE)
            now = time.time()
            if r:
                k = sys.stdin.read(1)
                if k in KEYS:
                    cmd, last_key = KEYS[k], now
                elif k in ('s', ' ', 'S'):
                    cmd, stop_until = (0, 0, 0), now + 0.5
                elif k == '+' or k == '=':
                    lin, ang = min(lin * 1.25, LIN_MAX), min(ang * 1.25, ANG_MAX)
                elif k == '-':
                    lin, ang = lin / 1.25, ang / 1.25
                elif k == '\x03':
                    break
                sys.stdout.write(f'\r speed lin={lin:.2f} m/s  ang={ang:.2f} rad/s   cmd={cmd}        ')
                sys.stdout.flush()
            if cmd != (0, 0, 0) and now - last_key > HOLD_TIMEOUT:
                cmd, stop_until = (0, 0, 0), now + 0.5
            if cmd != (0, 0, 0) or now < stop_until:
                send(cmd)      # quiet when idle so other controllers (SMC) are not overridden
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            send((0, 0, 0))
            time.sleep(0.02)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.try_shutdown()
        print('\nstopped.')


if __name__ == '__main__':
    main()
