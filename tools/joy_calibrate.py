#!/usr/bin/env python3
"""Interactive joystick calibration -> config/joy_map.json. Reads /dev/input/jsN directly.
For each step: follow the prompt, push/press when countdown starts, HOLD until it says release."""
import json
import os
import select
import struct
import sys
import time

import glob
DEV = sys.argv[1] if len(sys.argv) > 1 else (sorted(glob.glob('/dev/input/js*')) or [None])[0]
if not DEV:
    sys.exit('no joystick found: plug in DS4 (USB) / press PS button, then retry')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'joy_map.json')
EV = struct.Struct('IhBB')   # time, value, type, number
BTN, AXIS, INIT = 0x01, 0x02, 0x80

axes, buttons = {}, {}


def pump(fd, dur):
    end = time.time() + dur
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.02)
        if r:
            data = os.read(fd, EV.size * 64)
            for i in range(0, len(data) - EV.size + 1, EV.size):
                _, v, t, n = EV.unpack_from(data, i)
                if t & AXIS:
                    axes[n] = v
                elif t & BTN:
                    buttons[n] = v


def countdown(fd, msg, hold=2.5):
    print(f'\n>>> {msg}')
    for k in (3, 2, 1):
        print(f'    in {k}...', end='\r', flush=True)
        pump(fd, 1.0)
    print('    NOW - hold it        ', flush=True)
    peak_ax, pressed = {}, set()
    end = time.time() + hold
    while time.time() < end:
        pump(fd, 0.05)
        for n, v in axes.items():
            d = v - rest[n]
            if abs(d) > abs(peak_ax.get(n, 0)):
                peak_ax[n] = d
        pressed |= {n for n, v in buttons.items() if v}
    print('    release.')
    pump(fd, 1.0)
    return peak_ax, pressed


def capture_axis(fd, msg):
    while True:
        peak, _ = countdown(fd, msg)
        if peak:
            n, d = max(peak.items(), key=lambda kv: abs(kv[1]))
            if abs(d) > 12000:
                print(f'    -> axis {n}, sign {"+" if d > 0 else "-"}')
                return {'axis': n, 'sign': 1 if d > 0 else -1, 'rest': rest[n]}
        print('    no clear axis movement, retry')


def capture_button(fd, msg, optional=False):
    while True:
        _, pressed = countdown(fd, msg + ('   (or do nothing to skip)' if optional else ''))
        pressed -= base_pressed
        if len(pressed) == 1:
            b = pressed.pop()
            print(f'    -> button {b}')
            return b
        if not pressed and optional:
            print('    skipped')
            return None
        print(f'    got {sorted(pressed) or "nothing"}, need exactly one button, retry')


fd = os.open(DEV, os.O_RDONLY | os.O_NONBLOCK)
print(f'Joystick: {DEV}\nRelease ALL sticks/buttons/triggers. Measuring rest in 2 s...')
pump(fd, 2.0)
rest = dict(axes)
base_pressed = {n for n, v in buttons.items() if v}
print(f'{len(rest)} axes, {len(buttons)} buttons found')

m = {'device': DEV}
m['vx'] = capture_axis(fd, 'LEFT stick: push fully UP  (= drive forward)')
m['vy'] = capture_axis(fd, 'LEFT stick: push fully LEFT  (= strafe left)')
m['wz'] = capture_axis(fd, 'RIGHT stick: push fully LEFT  (= rotate left / CCW)')
m['deadman'] = capture_button(fd, 'Press and HOLD L1 (left shoulder)  = ENABLE button, must hold to drive')
m['turbo'] = capture_button(fd, 'Press and HOLD R1 (right shoulder) = TURBO (faster)', optional=True)
m['stop'] = capture_button(fd, 'Press and HOLD CIRCLE / B  = EMERGENCY STOP')

for k in ('vx', 'vy', 'wz'):
    if [m[j]['axis'] for j in ('vx', 'vy', 'wz')].count(m[k]['axis']) > 1:
        print(f'WARNING: axis {m[k]["axis"]} used twice - rerun calibration')
os.makedirs(os.path.dirname(OUT), exist_ok=True)
json.dump(m, open(OUT, 'w'), indent=2)
print(f'\nsaved {os.path.abspath(OUT)}:\n{json.dumps(m, indent=2)}')
