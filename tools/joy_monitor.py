#!/usr/bin/env python3
"""Print raw joystick events (buttons + big axis moves). Ctrl-C to quit."""
import os, select, struct, sys, time
import glob
DEV = sys.argv[1] if len(sys.argv) > 1 else (sorted(glob.glob('/dev/input/js*')) or [None])[0]
if not DEV:
    sys.exit('no joystick found: plug in DS4 (USB) / press PS button, then retry')
EV = struct.Struct('IhBB')
fd = os.open(DEV, os.O_RDONLY | os.O_NONBLOCK)
last = {}
print(f'reading {DEV}: press L1, move left stick, press circle...')
try:
    while True:
        r, _, _ = select.select([fd], [], [], 0.5)
        if not r:
            continue
        data = os.read(fd, EV.size * 64)
        for i in range(0, len(data) - EV.size + 1, EV.size):
            _, v, t, n = EV.unpack_from(data, i)
            init = ' (init)' if t & 0x80 else ''
            if t & 0x01:
                print(f'button {n} = {v}{init}', flush=True)
            elif t & 0x02:
                if abs(v - last.get(n, v)) > 8000 or init or abs(v) > 30000 and abs(last.get(n, 0)) <= 30000:
                    print(f'axis {n} = {v}{init}', flush=True)
                    last[n] = v
                last.setdefault(n, v)
except KeyboardInterrupt:
    pass
