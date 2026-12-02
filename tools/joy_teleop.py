#!/usr/bin/env python3
"""Mecanum joystick teleop from laptop. Uses config/joy_map.json (run joy_calibrate.py first).
Hold ENABLE (L1 or L2) to drive:  left stick = forward/back + strafe,  right stick X = rotate.
Release ENABLE -> stop.  STOP button (circle) -> stop + latch until ENABLE pressed again.
Joystick unplugged / no events -> stop."""
import os as _os
# force MentorPi DDS settings regardless of ~/.bashrc (must run before rclpy import)
_os.environ['ROS_DOMAIN_ID'] = '91'
_os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
_os.environ.pop('ROS_LOCALHOST_ONLY', None)
_os.environ.pop('CYCLONEDDS_URI', None)
import json
import os
import select
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

HERE = os.path.dirname(os.path.abspath(__file__))
MAP = json.load(open(os.path.join(HERE, '..', 'config', 'joy_map.json')))
EV = struct.Struct('IhBB')
BTN, AXIS = 0x01, 0x02

import argparse
ap = argparse.ArgumentParser(description='mecanum joystick teleop')
ap.add_argument('--vx', type=float, default=0.10, help='max forward/back m/s at full stick')
ap.add_argument('--vy', type=float, default=0.10, help='max strafe m/s at full stick')
ap.add_argument('--wz', type=float, default=0.40, help='max rotate rad/s at full stick')
ap.add_argument('--turbo', type=float, default=2.0, help='multiplier while R1 held')
ARGS = ap.parse_args()

VX_MAX, VY_MAX, WZ_MAX = ARGS.vx, ARGS.vy, ARGS.wz
TURBO = ARGS.turbo
CAP = (0.5, 0.5, 2.0)          # hard safety caps (m/s, m/s, rad/s) - never exceeded
DEADZONE = 0.12
RATE = 20.0
# D-pad (DS4 axes 6/7): up/down = linear (vx+vy) x1.25 / /1.25, right/left = angular x1.25 / /1.25
DPAD_X, DPAD_Y = 6, 7
STEP = 1.25


def norm(raw, cal):
    v = (raw - cal['rest']) / 32767.0 * cal['sign']
    v = max(-1.0, min(1.0, v))
    if abs(v) < DEADZONE:
        return 0.0
    return (abs(v) - DEADZONE) / (1 - DEADZONE) * (1 if v > 0 else -1)   # rescale past deadzone


def find_js():
    """Return /dev/input/jsN of the gamepad (by name), else first js device, else None."""
    import glob
    best, any_js = None, None
    try:
        blocks = open('/proc/bus/input/devices').read().split('\n\n')
    except OSError:
        blocks = []
    for b in blocks:
        name = next((l.split('=', 1)[1].strip('"') for l in b.splitlines() if l.startswith('N: Name=')), '')
        js = next((w for l in b.splitlines() if l.startswith('H: Handlers=') for w in l.split('=', 1)[1].split() if w.startswith('js')), None)
        if not js:
            continue
        any_js = any_js or f'/dev/input/{js}'
        low = name.lower()
        if any(k in low for k in ('controller', 'gamepad', 'joystick', 'sony', 'xbox', 'dualshock', 'dualsense')) \
                and not any(k in low for k in ('motion', 'touchpad')):
            best = best or f'/dev/input/{js}'
    return best or any_js or (sorted(glob.glob('/dev/input/js*')) or [None])[0]


def open_js(wait=True):
    """Find + open joystick; if absent, wait (print once) until plugged in."""
    told = False
    while True:
        dev = find_js()
        if dev:
            try:
                fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
                print(f'\njoystick: {dev}')
                return fd
            except OSError as e:
                if not told:
                    print(f'\ncannot open {dev}: {e}')
        if not wait:
            sys.exit('no joystick found')
        if not told:
            print('\nwaiting for joystick... plug in DS4 (USB) / press PS button', flush=True)
            told = True
        time.sleep(1.0)


def main():
    fd = open_js()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we handle Ctrl-C -> final zero still sends
    node = rclpy.create_node('joy_teleop_laptop')
    pub = node.create_publisher(Twist, '/controller/cmd_vel', 10)
    from std_msgs.msg import Empty
    estop_pub = node.create_publisher(Empty, '/smc/estop', 10)   # Circle also kills SMC runs
    prev_stop = False
    axes, btns = {}, {}
    lin_k, ang_k = 1.0, 1.0
    prev_dpad = (0, 0)
    latched = False
    prev_enable = False
    was_moving = False
    stop_until = 0.0
    last_status = 0.0
    n_events = 0
    print(__doc__)
    print(f'publishing to /controller/cmd_vel  domain={_os.environ.get("ROS_DOMAIN_ID")} rmw={_os.environ.get("RMW_IMPLEMENTATION")}')

    def zero():
        try:
            pub.publish(Twist())
        except Exception:
            pass

    try:
        while rclpy.ok():
            r, _, _ = select.select([fd], [], [], 1.0 / RATE)
            if r:
                try:
                    data = os.read(fd, EV.size * 64)
                except OSError:
                    for _ in range(5):
                        zero()
                        time.sleep(0.02)
                    print('\njoystick disconnected -> STOP sent, waiting for reconnect')
                    os.close(fd)
                    axes.clear(); btns.clear()
                    was_moving, latched = False, False
                    fd = open_js()
                    continue
                for i in range(0, len(data) - EV.size + 1, EV.size):
                    _, v, t, n = EV.unpack_from(data, i)
                    n_events += 1
                    if t & AXIS:
                        axes[n] = v
                    elif t & BTN:
                        btns[n] = v
            now = time.time()
            dpad = (int(axes.get(DPAD_X, 0) / 30000), int(axes.get(DPAD_Y, 0) / 30000))
            if dpad != prev_dpad:
                if dpad[1] == -1:
                    lin_k = min(lin_k * STEP, CAP[0] / max(VX_MAX, VY_MAX))
                elif dpad[1] == 1:
                    lin_k /= STEP
                elif dpad[0] == 1:
                    ang_k = min(ang_k * STEP, CAP[2] / WZ_MAX)
                elif dpad[0] == -1:
                    ang_k /= STEP
                if dpad != (0, 0):
                    print(f'\n speed: vx_max={VX_MAX*lin_k:.2f} vy_max={VY_MAX*lin_k:.2f} m/s  '
                          f'wz_max={WZ_MAX*ang_k:.2f} rad/s')
                prev_dpad = dpad
            dm = MAP['deadman'] if isinstance(MAP['deadman'], list) else [MAP['deadman']]
            enable = any(btns.get(b, 0) == 1 for b in dm)
            stop_btn = btns.get(MAP['stop'], 0) == 1
            if stop_btn and not prev_stop:
                for _ in range(3):
                    estop_pub.publish(Empty())
            prev_stop = stop_btn
            if stop_btn:
                latched = True
            elif latched and enable and not prev_enable:
                latched = False      # re-arm: stop released, then fresh ENABLE press
            prev_enable = enable
            if enable and not latched:
                k = TURBO if MAP.get('turbo') is not None and btns.get(MAP['turbo'], 0) == 1 else 1.0
                g = lambda key: norm(axes.get(MAP[key]['axis'], MAP[key]['rest']), MAP[key])
                t = Twist()
                t.linear.x = min(CAP[0], VX_MAX * lin_k * k) * g('vx')
                t.linear.y = min(CAP[1], VY_MAX * lin_k * k) * g('vy')
                t.angular.z = min(CAP[2], WZ_MAX * ang_k * k) * g('wz')
                pub.publish(t)
                was_moving = True
                sys.stdout.write(f'\r vx={t.linear.x:+.2f} vy={t.linear.y:+.2f} wz={t.angular.z:+.2f} {"TURBO" if k > 1 else "     "}   ')
                sys.stdout.flush()
            else:
                if now - last_status > 0.5:   # idle heartbeat: shows what joystick reads
                    last_status = now
                    sys.stdout.write(f"\r idle  enable(L1/L2)={[btns.get(b, '-') for b in (MAP['deadman'] if isinstance(MAP['deadman'], list) else [MAP['deadman']])]} "
                                     f"stop={btns.get(MAP['stop'], '-')} latched={latched} "
                                     f"stickY={axes.get(MAP['vx']['axis'], '-')} events={n_events}      ")
                    sys.stdout.flush()
                if was_moving:
                    stop_until = now + 0.5
                    was_moving = False
                    sys.stdout.write('\r STOP' + (' (latched: release circle, press L1 again)' if latched else '') + ' ' * 30)
                    sys.stdout.flush()
                if now < stop_until:
                    zero()   # brief zero burst, then quiet so SMC is not overridden
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            zero()
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()
        print('\nstopped.')


if __name__ == '__main__':
    main()
