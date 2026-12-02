"""Obstacle avoidance + push recovery around a reference path (diff-drive).

RefPath        : global reference (e.g. figure-8) sampled by arc length s, with nominal speed v(s).
FrenetPlanner  : from robot's ACTUAL Frenet state (s, d, d'), sample smooth quintic lateral offsets
                 d(s) -> target offset dk, reject candidates hitting lidar points, pick min cost.
                 Same mechanism handles obstacles (swerve) and pushes (start at real d, return to 0).
ProgressGovernor: reference arc length advances at nominal speed but never more than `lead` ahead of
                 the robot (pushed back -> waits; pushed forward -> catches up; blocked -> stops).
cbf_filter     : Control Barrier Function safety filter on (v, w): keeps look-ahead point >= D from
                 every obstacle point, minimal change to the SMC command.
"""
import math

import numpy as np


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class RefPath:
    def __init__(self, xy, v):
        xy = np.asarray(xy, float)
        seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
        keep = np.r_[True, seg > 1e-5]                       # drop duplicate points (ramp start)
        self.x, self.y, v = xy[keep, 0], xy[keep, 1], np.asarray(v, float)[keep]
        self.s = np.r_[0.0, np.cumsum(np.hypot(np.diff(self.x), np.diff(self.y)))]
        self.v = v
        self.th = np.unwrap(np.arctan2(np.gradient(self.y), np.gradient(self.x)))
        self.L = float(self.s[-1])

    def at(self, s):
        s = np.clip(s, 0.0, self.L)
        x = np.interp(s, self.s, self.x)
        y = np.interp(s, self.s, self.y)
        th = np.interp(s, self.s, self.th)
        v = np.interp(s, self.s, self.v)
        return x, y, th, v

    def frenet_xy(self, s, d):
        x, y, th, _ = self.at(s)
        return x - np.sin(th) * d, y + np.cos(th) * d         # normal points LEFT

    def project(self, px, py, s_guess, win=0.8):
        """closest point within +-win of s_guess (local search: figure-8 crossing safe). returns s, d."""
        m = (self.s >= s_guess - win) & (self.s <= s_guess + win)
        idx = np.nonzero(m)[0]
        if len(idx) == 0:
            idx = np.arange(len(self.s))
        dist2 = (self.x[idx] - px) ** 2 + (self.y[idx] - py) ** 2
        i = int(idx[np.argmin(dist2)])
        # refine on segment i..i+1
        j = min(i + 1, len(self.s) - 1)
        ax, ay = self.x[i], self.y[i]
        bx, by = self.x[j] - ax, self.y[j] - ay
        L2 = bx * bx + by * by
        t = 0.0 if L2 < 1e-12 else np.clip(((px - ax) * bx + (py - ay) * by) / L2, 0.0, 1.0)
        s = self.s[i] + t * (self.s[j] - self.s[i])
        _, _, th, _ = self.at(s)
        cx, cy = ax + t * bx, ay + t * by
        d = -np.sin(th) * (px - cx) + np.cos(th) * (py - cy)
        return float(s), float(d)


class Quintic:
    """d(s) from (d0, d0', d0'') at s0 to (dk, 0, 0) at s0+T, constant dk after."""

    def __init__(self, s0, d0, dd0, ddd0, dk, T):
        self.s0, self.T, self.dk = s0, T, dk
        A = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
        b = np.array([dk - d0 - dd0 * T - 0.5 * ddd0 * T ** 2, -dd0 - ddd0 * T, -ddd0])
        c3, c4, c5 = np.linalg.solve(A, b)
        self.c = np.array([d0, dd0, 0.5 * ddd0, c3, c4, c5])

    def eval(self, s):
        """returns d, d', d'' (vectorised)."""
        u = np.clip(np.asarray(s, float) - self.s0, 0.0, self.T)
        c = self.c
        d = c[0] + c[1] * u + c[2] * u ** 2 + c[3] * u ** 3 + c[4] * u ** 4 + c[5] * u ** 5
        d1 = c[1] + 2 * c[2] * u + 3 * c[3] * u ** 2 + 4 * c[4] * u ** 3 + 5 * c[5] * u ** 4
        d2 = 2 * c[2] + 6 * c[3] * u + 12 * c[4] * u ** 2 + 20 * c[5] * u ** 3
        after = np.asarray(s, float) - self.s0 > self.T
        return np.where(after, self.dk, d), np.where(after, 0.0, d1), np.where(after, 0.0, d2)

    def jerk_cost(self):
        u = np.linspace(0, self.T, 20)
        c = self.c
        d3 = 6 * c[3] + 24 * c[4] * u + 60 * c[5] * u ** 2
        return float(np.mean(d3 ** 2) * self.T)


class FrenetPlanner:
    def __init__(self, offsets=(-0.6, -0.45, -0.3, -0.15, 0.0, 0.15, 0.3, 0.45, 0.6), horizon=1.6,
                 T_shift=0.9, robot_r=0.16, margin=0.10, soft=0.25, ds=0.05,
                 w_off=1.0, w_change=0.6, w_jerk=0.02, w_clear=4.0):
        self.offsets, self.horizon, self.T_shift = np.array(offsets), horizon, T_shift
        self.r_hard = robot_r + margin
        self.soft, self.ds = soft, ds
        self.w = dict(off=w_off, change=w_change, jerk=w_jerk, clear=w_clear)
        self.d_prev = 0.0
        self.best = None
        self.blocked = False

    def start_state(self, s_r, d_meas, resync=0.15):
        """Frenet replanning start: continue from previous plan (d, d') while the robot is on it;
        resync to the MEASURED offset only when off by > resync (push / big disturbance).
        (Measured heading is NOT used: skid compensation tilts the nose on purpose.)"""
        if self.best is not None:
            d_p, d1_p, _ = self.best.eval(s_r)
            if abs(d_meas - float(d_p)) < resync:
                return float(d_p), float(d1_p)
        return float(d_meas), 0.0

    def plan(self, path, s0, d0, dd0, obs):
        """obs: Nx2 obstacle points (map frame). returns chosen Quintic or None if blocked."""
        s_eval = s0 + np.arange(self.ds, self.horizon + 1e-9, self.ds)
        s_eval = s_eval[s_eval <= path.L]
        if len(s_eval) == 0:
            s_eval = np.array([min(s0 + self.ds, path.L)])
        # transition length: longer if starting far off the path (gentle rejoin)
        T = max(self.T_shift, 0.6 + 1.5 * abs(d0))
        best, best_cost = None, np.inf
        for dk in self.offsets:
            q = Quintic(s0, d0, dd0, 0.0, dk, T)
            d, _, _ = q.eval(s_eval)
            px, py = path.frenet_xy(s_eval, d)
            if len(obs):
                D = np.sqrt(((px[:, None] - obs[None, :, 0]) ** 2 + (py[:, None] - obs[None, :, 1]) ** 2).min(axis=1))
                if D.min() < self.r_hard:
                    continue
                clear_pen = np.sum(np.maximum(0.0, self.r_hard + self.soft - D) ** 2)
            else:
                clear_pen = 0.0
            cost = (self.w['off'] * dk ** 2 + self.w['change'] * (dk - self.d_prev) ** 2
                    + self.w['jerk'] * q.jerk_cost() + self.w['clear'] * clear_pen)
            if cost < best_cost:
                best, best_cost = q, cost
        if best is None and self.best is not None and self._clear(path, self.best, s_eval, obs):
            best = self.best                     # no new candidate fits, but the plan we follow is still clear
        self.blocked = best is None
        if best is not None:
            self.d_prev, self.best = best.dk, best
        return best


def _clear_impl(self, path, q, s_eval, obs):
    if not len(obs):
        return True
    d, _, _ = q.eval(s_eval)
    px, py = path.frenet_xy(s_eval, d)
    D = np.sqrt(((px[:, None] - obs[None, :, 0]) ** 2 + (py[:, None] - obs[None, :, 1]) ** 2).min(axis=1))
    return bool(D.min() >= self.r_hard)


FrenetPlanner._clear = _clear_impl


class ProgressGovernor:
    """reference arc length: advances at nominal speed, stays within [s_robot, s_robot + lead]."""

    def __init__(self, lead=0.35):
        self.lead = lead
        self.s = 0.0

    def step(self, s_robot, v_nom, dt, go=True):
        if go:
            self.s += v_nom * dt
        self.s = min(max(self.s, s_robot), s_robot + self.lead)
        return self.s


def predict_pose(pose, u_hist, dt, gain=(0.87, 0.95)):
    """roll pose forward with commands already sent but not yet executed (actuation delay)."""
    p = np.array(pose, float)
    for u in u_hist:
        p = p + np.array([math.cos(p[2]) * u[0] * gain[0], math.sin(p[2]) * u[0] * gain[0], u[2] * gain[1]]) * dt
    return p


def cbf_filter(u, pose, obs, l=0.10, D=0.20, gamma=1.5, radius=1.2, iters=60, u_max=(0.25, 0.8), stop_r=0.25):
    """min ||u' - u|| s.t. h_dot >= -gamma h for look-ahead point P = p + l*[cos, sin], h = |P-o|^2 - D^2.
    returns (v, w), active flag, min distance robot->obstacle."""
    v, w = float(u[0]), float(u[2])
    if len(obs) == 0:
        return v, w, False, np.inf
    c, s = math.cos(pose[2]), math.sin(pose[2])
    P = np.array([pose[0] + l * c, pose[1] + l * s])
    rel = P[None, :] - obs
    dist2 = (rel ** 2).sum(axis=1)
    near = dist2 < radius ** 2
    dmin = float(np.sqrt(((obs - pose[:2]) ** 2).sum(axis=1)).min())
    if not near.any():
        return v, w, False, dmin
    rel, dist2 = rel[near], dist2[near]
    J = np.array([[c, -l * s], [s, l * c]])                  # P_dot = J [v, w]
    A = 2.0 * rel @ J                                        # a_i . [v, w] >= b_i
    b = -gamma * (dist2 - D ** 2)
    x = np.array([v, w])
    active = False
    for _ in range(iters):                                   # Hildreth-style sequential projection
        viol = A @ x - b
        k = int(np.argmin(viol))
        if viol[k] >= -1e-6:
            break
        a = A[k]
        x = x + (b[k] - a @ x) / max(a @ a, 1e-9) * a
        active = True
    v2, w2 = float(np.clip(x[0], -u_max[0], u_max[0])), float(np.clip(x[1], -u_max[1], u_max[1]))
    # hard stop: obstacle within stop_r in the front half-plane -> no forward motion
    rel_r = obs - pose[:2]
    front = rel_r @ np.array([c, s]) > 0
    if np.any(front & ((rel_r ** 2).sum(axis=1) < stop_r ** 2)) and v2 > 0:
        v2, active = 0.0, True
    return v2, w2, active, dmin


# ======================= A* rejoin planner (pushes + obstacles) =======================
import heapq  # noqa: E402


class AStarRejoin:
    """Local occupancy grid around the robot from obstacle points -> A* to the first free point on the
    reference >= `ahead` m beyond the robot's progress -> shortcut-smoothed path (RefPath) to track."""

    def __init__(self, size=4.0, res=0.05, robot_r=0.16, margin=0.14, ahead=0.8, search=2.5, max_approach=1.05, w_corr=6.0):
        self.size, self.res = size, res
        self.default_size = size
        self.n = int(round(size / res))
        self.infl = robot_r + margin
        self.ahead, self.search = ahead, search
        self.w_corr = w_corr          # corridor weight: route hugs the reference, bulges only around obstacles
        self.max_approach = max_approach   # rad: reject join points approached > ~60 deg off the path direction

    def _grid(self, cx, cy, obs):
        ox, oy = cx - self.size / 2, cy - self.size / 2
        occ = np.zeros((self.n, self.n), bool)
        if len(obs):
            r = int(math.ceil(self.infl / self.res))
            yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
            disk = (xx ** 2 + yy ** 2) * self.res ** 2 <= self.infl ** 2
            ij = np.floor((obs - [ox, oy]) / self.res).astype(int)
            for i, j in ij:
                i0, i1, j0, j1 = i - r, i + r + 1, j - r, j + r + 1
                if i1 <= 0 or j1 <= 0 or i0 >= self.n or j0 >= self.n:
                    continue
                a0, b0 = max(i0, 0), max(j0, 0)
                a1, b1 = min(i1, self.n), min(j1, self.n)
                occ[b0:b1, a0:a1] |= disk[b0 - j0:b1 - j0, a0 - i0:a1 - i0]
        return occ, ox, oy

    def _free(self, occ, ox, oy, x, y):
        i, j = int((x - ox) / self.res), int((y - oy) / self.res)
        return 0 <= i < self.n and 0 <= j < self.n and not occ[j, i]

    def _los(self, occ, ox, oy, a, b):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        for t in np.linspace(0, 1, max(2, int(L / (self.res * 0.5)))):
            if not self._free(occ, ox, oy, a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])):
                return False
        return True

    def plan(self, path, pose, s_left, obs, s_hint=None, back=0.0, d_off=0.0, exact_join=False):
        """Route back to the reference, CONTINUING from s_left (progress where the robot left the path).
        goal  = first free path point at s >= s_left + 0.3 (searching forward ALONG the path only: no branch
                hopping); s_hint keeps a previously chosen goal while it stays free.
        approach: A* targets a point `back` m before the goal on the path tangent, then drives straight in,
                so the robot arrives aligned with the path direction.
        exact_join: return to s_left after displacement/relocalization. If that
        checkpoint is blocked/outside the local grid, wait; never choose a later lap.
        returns (RefPath route+tail, s_join) or (None, None)."""
        center = np.asarray(pose[:2], float)
        self.size = self.default_size
        if exact_join:
            checkpoint = np.asarray(path.at(s_left)[:2], float)
            center = (center + checkpoint) / 2
            self.size = min(12.0, max(self.default_size, float(np.max(np.abs(np.asarray(pose[:2]) - checkpoint))) + 2.0))
        self.n = int(math.ceil(self.size / self.res))
        occ, ox, oy = self._grid(*center, obs)
        si, sj = int((pose[0] - ox) / self.res), int((pose[1] - oy) / self.res)
        if not (0 <= si < self.n and 0 <= sj < self.n):
            return None, None
        occ[max(sj - 2, 0):sj + 3, max(si - 2, 0):si + 3] = False      # robot's own cell always free
        inside = lambda x, y: abs(x - center[0]) < self.size / 2 - 0.1 and abs(y - center[1]) < self.size / 2 - 0.1
        cands = []
        if s_hint is not None and s_hint >= s_left:
            cands.append(float(s_hint))
        # if the path ahead is blocked, the goal must lie PAST the blocked stretch (pass the obstacle, then rejoin)
        s_min = s_left + 0.3  # displacement must not advance the saved checkpoint
        s_scan = np.arange(s_left, min(s_left + 2.0, path.L), 0.05)
        if len(s_scan):
            xs, ys, _, _ = path.at(s_scan)
            blk = np.array([not self._free(occ, ox, oy, float(x), float(y)) for x, y in zip(xs, ys)])
            if blk.any():
                last = int(np.nonzero(blk)[0][-1])
                # end of the FIRST contiguous blocked stretch
                first = int(np.nonzero(blk)[0][0])
                k = first
                while k + 1 < len(blk) and blk[k + 1]:
                    k += 1
                s_min = max(s_min, float(s_scan[k]) + 0.3)
        cands = [c for c in cands if c >= s_min]
        cands += list(np.arange(s_min, min(s_min + self.search, path.L), 0.05))
        if exact_join:
            cands = [float(np.clip(s_left, 0.0, path.L))]
        goal = s_join = appr = None
        for s in cands:
            gx, gy, thg, _ = map(float, path.at(s))
            if not (self._free(occ, ox, oy, gx, gy) and inside(gx, gy)):
                continue
            if not all(self._free(occ, ox, oy, *map(float, path.at(s2)[:2])) for s2 in np.arange(s, min(s + 0.3, path.L), 0.05)):
                continue
            ax, ay = gx - back * math.cos(thg), gy - back * math.sin(thg)
            if back > 0 and math.hypot(ax - pose[0], ay - pose[1]) > 0.15 and self._free(occ, ox, oy, ax, ay) and inside(ax, ay) \
                    and self._los(occ, ox, oy, (ax, ay), (gx, gy)):
                appr = (ax, ay)
            goal, s_join = (gx, gy), float(s)
            break
        if goal is None:
            return None, None
        tgt = appr or goal
        goal = (int((tgt[0] - ox) / self.res), int((tgt[1] - oy) / self.res))
        # corridor cost: distance of every cell to the reference stretch [s_left-0.3, s_join+0.5]
        ss = np.arange(max(s_left - 0.3, 0.0), min(s_join + 0.5, path.L), 0.03)
        rx, ry, _, _ = path.at(ss)
        gx_ = ox + (np.arange(self.n) + 0.5) * self.res
        X, Y = np.meshgrid(gx_, oy + (np.arange(self.n) + 0.5) * self.res)
        dcorr = np.full(X.shape, np.inf)
        for k in range(0, len(rx), 4):                       # chunked to bound memory
            dx = X[..., None] - rx[None, None, k:k + 4]
            dy = Y[..., None] - ry[None, None, k:k + 4]
            dcorr = np.minimum(dcorr, np.sqrt(dx ** 2 + dy ** 2).min(axis=2))
        corr = 1.0 + self.w_corr * dcorr
        # A* 8-connected, octile heuristic
        start = (si, sj)
        openh = [(0.0, start)]
        g = {start: 0.0}
        parent = {start: None}
        moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        found = False
        while openh:
            _, cur = heapq.heappop(openh)
            if cur == goal:
                found = True
                break
            for di, dj, c in moves:
                nb = (cur[0] + di, cur[1] + dj)
                if not (0 <= nb[0] < self.n and 0 <= nb[1] < self.n) or occ[nb[1], nb[0]]:
                    continue
                if di and dj and (occ[cur[1], nb[0]] or occ[nb[1], cur[0]]):
                    continue  # no diagonal shortcut through inflated obstacle corners
                ng = g[cur] + c * corr[nb[1], nb[0]]
                if ng < g.get(nb, 1e18):
                    g[nb], parent[nb] = ng, cur
                    dx, dy = abs(goal[0] - nb[0]), abs(goal[1] - nb[1])
                    heapq.heappush(openh, (ng + max(dx, dy) + 0.4142 * min(dx, dy), nb))
        if not found:
            return None, None
        cells = []
        c = goal
        while c is not None:
            cells.append(c)
            c = parent[c]
        pts = [(ox + (i + 0.5) * self.res, oy + (j + 0.5) * self.res) for i, j in cells[::-1]]
        pts[0] = (float(pose[0]), float(pose[1]))
        # shortcut smoothing (line of sight)
        sm, k = [pts[0]], 0
        while k < len(pts) - 1:
            j = len(pts) - 1
            while j > k + 1 and not self._los(occ, ox, oy, pts[k], pts[j]):
                j -= 1
            sm.append(pts[j])
            k = j
        if appr is not None or exact_join:                     # preserve the exact physical checkpoint
            sm.append(tuple(map(float, path.at(s_join)[:2])))
        # append a stretch of the reference after the join point (smooth hand-over)
        tail = []
        for s in np.arange(s_join + 0.05, min(s_join + 0.8, path.L), 0.05):
            pt = tuple(map(float, path.at(s)[:2]))
            if not self._los(occ, ox, oy, tail[-1] if tail else sm[-1], pt):
                break
            tail.append(pt)
        dense = []
        for a, b in zip(sm[:-1], sm[1:]):
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            for t in np.linspace(0, 1, max(2, int(L / 0.02)), endpoint=False):
                dense.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        dense.append(sm[-1])
        dense += tail
        dense = np.array(dense)
        unsmoothed = dense.copy()
        # light smoothing of corners (moving average, endpoints fixed)
        if len(dense) > 9:
            k = np.ones(9) / 9
            for dim in (0, 1):
                sm_ = np.convolve(dense[:, dim], k, 'same')
                dense[4:-4, dim] = sm_[4:-4]
        if exact_join:
            checkpoint = np.asarray(path.at(s_join)[:2], float)
            dense[np.argmin(np.linalg.norm(dense - checkpoint, axis=1))] = checkpoint
        if not all(self._los(occ, ox, oy, a, b) for a, b in zip(dense[:-1], dense[1:])):
            dense = unsmoothed
        _, _, _, vnom = path.at(s_join)
        return RefPath(dense, np.full(len(dense), max(float(vnom), 0.08))), s_join


def align_in_place(route_heading, robot_heading, thresh=0.8, k=1.5, w_max=0.6):
    """diff-drive: if the route points far from where the robot faces, rotate on the spot first.
    returns (v, w) command or None when aligned enough to drive."""
    err = float(_wrap(route_heading - robot_heading))
    if abs(err) < thresh:
        return None
    return 0.0, float(np.clip(k * err, -w_max, w_max))


def route_needs_replan(route, pose, obs, infl, max_off=0.20):
    """replan only if the route is now blocked (moved obstacle) or the robot is far off it (pushed again)."""
    if route is None:
        return True
    d = np.hypot(route.x - pose[0], route.y - pose[1])
    if d.min() > max_off:
        return True
    if len(obs):
        D = np.sqrt(((route.x[:, None] - obs[None, :, 0]) ** 2 + (route.y[:, None] - obs[None, :, 1]) ** 2).min(axis=1))
        if D.min() < infl * 0.9:
            return True
    return False
