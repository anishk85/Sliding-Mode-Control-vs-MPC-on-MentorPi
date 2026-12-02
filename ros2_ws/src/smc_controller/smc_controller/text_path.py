"""Text -> drivable path for a diff-drive robot ("write ANISH on the floor").

Letters are polylines in a unit box (width 0.6, height 1.0), drawn left->right along +x, up = +y.
Each letter: list of strokes; consecutive strokes are joined by TRAVEL (pen-up) moves.
Output (robot start frame): dense points, ink mask, and CORNERS where the robot must stop and
turn in place (heading change > corner_deg). Smooth curves (S) are densified and do not stop.
"""
import math

import numpy as np

# stroke lists per letter, unit box w=0.6 h=1.0. One stroke = continuous ink polyline.
# Retrace (going back along a line) is allowed: it becomes a 180 deg in-place turn.
LETTERS = {
    'A': [[(0.0, 0.0), (0.3, 1.0), (0.6, 0.0), (0.45, 0.5), (0.15, 0.5)]],
    'N': [[(0.0, 0.0), (0.0, 1.0), (0.6, 0.0), (0.6, 1.0)]],
    'I': [[(0.3, 1.0), (0.3, 0.0)]],
    'H': [[(0.0, 0.0), (0.0, 1.0), (0.0, 0.5), (0.6, 0.5), (0.6, 1.0), (0.6, 0.0)]],
    'S': 'S',          # generated curve
    'O': 'O',
    'L': [[(0.0, 1.0), (0.0, 0.0), (0.6, 0.0)]],
    'T': [[(0.0, 1.0), (0.6, 1.0), (0.3, 1.0), (0.3, 0.0)]],
    'V': [[(0.0, 1.0), (0.3, 0.0), (0.6, 1.0)]],
    'M': [[(0.0, 0.0), (0.0, 1.0), (0.3, 0.45), (0.6, 1.0), (0.6, 0.0)]],
    'E': [[(0.6, 1.0), (0.0, 1.0), (0.0, 0.5), (0.45, 0.5), (0.0, 0.5), (0.0, 0.0), (0.6, 0.0)]],
    'K': [[(0.0, 1.0), (0.0, 0.0), (0.0, 0.4), (0.6, 1.0), (0.18, 0.58), (0.6, 0.0)]],
    'C': 'C',
}


def _arc(cx, cy, r, a0, a1, n=14):
    a = np.linspace(a0, a1, n)
    return [(cx + r * math.cos(t), cy + r * math.sin(t)) for t in a]


def _curve(ch):
    if ch == 'S':      # top bowl (ccw from right) then bottom bowl (cw), smooth
        top = _arc(0.3, 0.75, 0.25, math.radians(10), math.radians(270), 18)
        bot = _arc(0.3, 0.25, 0.25, math.radians(90), math.radians(-170), 18)
        return [top + bot[1:]]
    if ch == 'O':
        return [_arc(0.3, 0.5, 0.3, math.radians(90), math.radians(450), 28)]
    if ch == 'C':
        return [_arc(0.3, 0.5, 0.3, math.radians(50), math.radians(310), 22)]
    raise KeyError(ch)


def build_text_path(text='ANISH', letter_h=0.5, spacing=0.3, step=0.01, corner_deg=35.0):
    """returns dict(xy Nx2, ink N bool, corners [(index, heading_after)], letters [(start_idx, ch)])
    in a frame where the robot starts at (0,0) facing +x and text runs along +x, up = +y."""
    sc = letter_h
    strokes, kinds = [], []                     # list of polylines; kind 'ink' / 'travel'
    pen = (0.0, 0.0)
    x_off = 0.0
    for ch in text.upper():
        if ch == ' ':
            x_off += 0.6 + spacing; continue
        spec = LETTERS[ch]
        letter_strokes = _curve(ch) if isinstance(spec, str) else spec
        for st in letter_strokes:
            pts = [((x_off + x) * sc, y * sc) for x, y in st]
            if math.hypot(pts[0][0] - pen[0], pts[0][1] - pen[1]) > 1e-6:
                strokes.append([pen, pts[0]]); kinds.append('travel')
            strokes.append(pts); kinds.append('ink')
            pen = pts[-1]
        x_off += 0.6 + spacing
    # densify
    xy, ink = [], []
    for st, k in zip(strokes, kinds):
        for a, b in zip(st[:-1], st[1:]):
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(L / step))
            for i in range(n):
                t = i / n
                xy.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))); ink.append(k == 'ink')
    xy.append(pen); ink.append(True)
    xy, ink = np.array(xy), np.array(ink)
    # remove duplicates
    keep = np.r_[True, np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1])) > 1e-6]
    xy, ink = xy[keep], ink[keep]
    # corners: heading change between incoming / outgoing direction over a short baseline
    hd = np.arctan2(np.diff(xy[:, 1]), np.diff(xy[:, 0]))
    corners = []
    i = 1
    while i < len(hd):
        d = (hd[i] - hd[i - 1] + math.pi) % (2 * math.pi) - math.pi
        if abs(d) > math.radians(corner_deg):
            corners.append((i, float(hd[i])))
        i += 1
    # merge near-duplicate corners (densify steps) - keep last heading within 2 cm
    merged = []
    for idx, h in corners:
        if merged and idx - merged[-1][0] <= 2:
            merged[-1] = (idx, h)
        else:
            merged.append((idx, h))
    first_heading = float(hd[0]) if len(hd) else 0.0
    return dict(xy=xy, ink=ink, corners=merged, first_heading=first_heading)


if __name__ == '__main__':
    r = build_text_path('ANISH')
    xy = r['xy']
    L = np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1])))
    print(f"points {len(xy)}  length {L:.2f} m  ink {r['ink'].mean()*100:.0f}%  corners {len(r['corners'])}  "
          f"bbox x[{xy[:,0].min():.2f},{xy[:,0].max():.2f}] y[{xy[:,1].min():.2f},{xy[:,1].max():.2f}]")
