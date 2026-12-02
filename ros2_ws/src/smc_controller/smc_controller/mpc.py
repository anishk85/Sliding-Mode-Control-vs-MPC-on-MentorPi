"""Locally tested nonlinear MPC for forward/turn (unicycle) tracking; no ROS.

Direct single shooting, Euler kinematics, bounded v/w, quadratic position/yaw,
feedforward and input-change costs. L-BFGS-B uses an analytic gradient and a
shifted warm start. This is a local optimizer, not a global optimality or
collision-avoidance guarantee; the navigation node retains its safety filter.
"""
from dataclasses import dataclass
import math
import time

import numpy as np
from scipy.optimize import minimize

from .smc_law import track_errors, wrap


@dataclass
class Reference:
    poses: np.ndarray                 # (N+1, 3), world x/y/yaw
    controls: np.ndarray              # (N, 2), nominal forward speed/yaw rate


class _Deadline(Exception):
    pass


class UnicycleMPC:
    def __init__(self, u_max=(.25, .25, .8), horizon=15, prediction_dt=.1,
                 q=(40., 40., 1.), r=(.1, .05), rd=(.5, .1), terminal_scale=4.,
                 max_iterations=30, max_solve_time=.015, ftol=1e-6):
        self.u_max = np.asarray(u_max, float)
        if self.u_max.shape != (3,) or not np.isfinite(self.u_max).all() or np.any(self.u_max <= 0):
            raise ValueError('MPC u_max must contain three finite positive limits')
        if isinstance(horizon, bool) or int(horizon) != horizon or not 2 <= horizon <= 100:
            raise ValueError('MPC horizon must be an integer in [2, 100]')
        if int(max_iterations) != max_iterations or max_iterations < 1:
            raise ValueError('MPC max_iterations must be a positive integer')
        for name, value in [('prediction_dt', prediction_dt), ('terminal_scale', terminal_scale), ('ftol', ftol)]:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'MPC {name} must be finite and positive')
        if not math.isfinite(max_solve_time) or max_solve_time < 0:
            raise ValueError('MPC max_solve_time must be nonnegative (0 = offline unlimited)')
        self.horizon, self.prediction_dt = int(horizon), float(prediction_dt)
        self.q, self.r, self.rd = (np.asarray(w, float) for w in (q, r, rd))
        for name, weights, size in [('q', self.q, 3), ('r', self.r, 2), ('rd', self.rd, 2)]:
            if weights.shape != (size,) or not np.isfinite(weights).all() or np.any(weights < 0):
                raise ValueError(f'MPC {name} needs {size} finite nonnegative weights')
        if np.any(self.q <= 0):
            raise ValueError('MPC pose weights must be positive')
        self.terminal_scale = float(terminal_scale)
        self.max_iterations, self.max_solve_time, self.ftol = int(max_iterations), float(max_solve_time), float(ftol)
        self.limits = self.u_max[[0, 2]]
        self.reset()

    def reset(self):
        self.plan = None
        self.applied = np.zeros(2)
        self.solve_ms = 0.; self.iterations = 0; self.cost = float('nan')
        self.status = 'idle'; self.converged = False; self.failed = False

    def observe_applied(self, u):
        """Feedback AFTER the shared compensation/safety/turn overrides, in model units."""
        a = np.asarray(u, float)
        if a.shape != (3,) or not np.isfinite(a).all():
            raise ValueError('applied MPC command must be a finite body [v, vy, w]')
        self.applied = np.clip(a[[0, 2]], -self.limits, self.limits)

    def rollout(self, p, controls):
        dt = self.prediction_dt
        theta = p[2] + dt * np.r_[0., np.cumsum(controls[:-1, 1])]
        states = np.empty((self.horizon + 1, 3)); states[0] = p
        states[1:, 0] = p[0] + dt * np.cumsum(controls[:, 0] * np.cos(theta))
        states[1:, 1] = p[1] + dt * np.cumsum(controls[:, 0] * np.sin(theta))
        states[1:, 2] = theta + dt * controls[:, 1]
        return states

    def objective(self, z, p, reference):
        """Cost and exact gradient w.r.t. NORMALIZED bounded decision variables."""
        u = np.asarray(z).reshape(self.horizon, 2) * self.limits
        states = self.rollout(p, u)
        error = states[1:] - reference.poses[1:]
        error[:, 2] = wrap(error[:, 2])
        weights = np.tile(self.q, (self.horizon, 1)); weights[-1] *= self.terminal_scale
        gx = weights * error
        eu = u - reference.controls
        du = u - np.vstack([self.applied, u[:-1]])
        cost = .5 * np.sum(error * gx) + .5 * np.sum(self.r * eu ** 2) + .5 * np.sum(self.rd * du ** 2)
        # Reverse accumulated adjoints, vectorized through the Euler integrator.
        future_xy = np.cumsum(gx[::-1, :2], axis=0)[::-1]
        c, s = np.cos(states[:-1, 2]), np.sin(states[:-1, 2])
        dt = self.prediction_dt
        turn_effect = dt * u[:, 0] * (-s * future_xy[:, 0] + c * future_xy[:, 1])
        grad = np.empty_like(u)
        grad[:, 0] = dt * (c * future_xy[:, 0] + s * future_xy[:, 1])
        grad[:, 1] = dt * (np.cumsum(gx[::-1, 2])[::-1] + np.r_[np.cumsum(turn_effect[:0:-1])[::-1], 0.])
        grad += self.r * eu + self.rd * du
        grad[:-1] -= self.rd * du[1:]
        return float(cost), (grad * self.limits).ravel()

    def step(self, p, p_d, v_d, w_d, vd_dot, dt, reference=None):
        """Same interface as UnicycleSMC, with an optional true reference preview.

        Limited solves use the best bounded, finite iterate (explicitly logged
        as time_limit/iteration_limit), not a claim of convergence. Solver or
        input errors return ZERO and failed=True; callers must not override it.
        The cooperative deadline is best effort, NOT a hard realtime watchdog.
        """
        started = time.perf_counter()
        self.failed = False; self.converged = False; self.iterations = 0
        self.cost = float('nan')
        e = np.zeros(3)
        try:
            p, p_d = np.asarray(p, float), np.asarray(p_d, float)
            if p.shape != (3,) or p_d.shape != (3,) or not np.isfinite(np.r_[p, p_d, v_d, w_d, vd_dot, dt]).all() or dt <= 0:
                raise ValueError('invalid pose/reference/control timestep')
            e = track_errors(p, p_d)
            if reference is None:
                reference = twist_reference(p_d, v_d, w_d, vd_dot, self.horizon, self.prediction_dt)
            poses, controls = np.asarray(reference.poses, float), np.asarray(reference.controls, float)
            if (poses.shape != (self.horizon + 1, 3) or controls.shape != (self.horizon, 2)
                    or not np.isfinite(poses).all() or not np.isfinite(controls).all()):
                raise ValueError('invalid MPC preview dimensions or nonfinite values')
            reference = Reference(poses, controls)
            if self.plan is None:
                seed = controls.copy()
            else:
                times = np.arange(self.horizon) * self.prediction_dt
                seed = np.column_stack([np.interp(times + dt, times, self.plan[:, j]) for j in range(2)])
            z0 = np.clip(seed / self.limits, -1., 1.).ravel()
            best_cost, gradient = self.objective(z0, p, reference)
            if not np.isfinite(best_cost) or not np.isfinite(gradient).all():
                raise ValueError('nonfinite initial MPC cost/gradient')
            best = z0.copy()
            seed_cost = best_cost

            def evaluate(z):
                nonlocal best, best_cost
                if self.max_solve_time and time.perf_counter() - started >= self.max_solve_time:
                    raise _Deadline()
                cost, grad = self.objective(z, p, reference)
                if not np.isfinite(cost) or not np.isfinite(grad).all():
                    raise ValueError('nonfinite MPC objective')
                if np.all(np.abs(z) <= 1. + 1e-9) and cost < best_cost:
                    best, best_cost = np.clip(z, -1., 1.).copy(), cost
                return cost, grad

            def iteration(_):
                self.iterations += 1

            try:
                result = minimize(evaluate, z0, jac=True, method='L-BFGS-B',
                                  bounds=[(-1., 1.)] * len(z0), callback=iteration,
                                  options={'maxiter': self.max_iterations, 'ftol': self.ftol, 'maxls': 15})
                if not np.isfinite(result.x).all() or not np.isfinite(result.fun):
                    raise ValueError('nonfinite MPC solution')
                if result.success:
                    self.status, self.converged = 'converged', True
                elif result.status == 1:
                    self.status = 'iteration_limit'
                else:
                    raise RuntimeError(f'solver status {result.status}: {result.message}')
            except _Deadline:
                if self.iterations == 0 and best_cost >= seed_cost:
                    raise RuntimeError('deadline before any solver progress')
                self.status = 'time_limit'
            self.plan = best.reshape(self.horizon, 2) * self.limits
            self.cost = best_cost
            v, w = self.plan[0]
            u = np.array([v, 0., w])
            self.observe_applied(u)  # standalone default; ROS nodes replace with filtered action
            return u, e, np.zeros(3)  # MPC has no sliding surface; do not mislabel cost as one
        except (ValueError, RuntimeError, FloatingPointError) as exc:
            self.failed = True; self.status = 'failed: ' + str(exc)
            self.plan = None; self.applied = np.zeros(2)
            return np.zeros(3), e, np.zeros(3)
        finally:
            self.solve_ms = (time.perf_counter() - started) * 1000.


def twist_reference(p, v, w, acceleration, horizon, dt):
    """Compatibility preview when callers only have the current target/twist."""
    poses = np.empty((horizon + 1, 3)); poses[0] = p
    controls = np.column_stack([v + acceleration * np.arange(horizon) * dt, np.full(horizon, w)])
    for k, (vk, wk) in enumerate(controls):
        th = poses[k, 2]
        poses[k + 1] = poses[k] + dt * np.array([vk * math.cos(th), vk * math.sin(th), wk])
    return Reference(poses, controls)


def time_reference(sample, t, horizon, dt, end_time, skid_comp=0.):
    """Preview the SAME world trajectory used by the time-based SMC runner."""
    poses, controls = [], []
    for k in range(horizon + 1):
        tk = min(t + k * dt, end_time)
        p, pdot = sample(tk)
        p = np.asarray(p, float).copy()
        v = math.cos(p[2]) * pdot[0] + math.sin(p[2]) * pdot[1]
        w = float(pdot[2])
        if t + k * dt >= end_time:
            v = w = 0.
        p[2] = wrap(p[2] - math.atan(skid_comp * w))
        poses.append(p); controls.append([v, w])
    return Reference(np.asarray(poses), np.asarray(controls[:-1]))


def path_reference(path, start_s, horizon, dt, skid_comp=0., stop_s=None, speed_scale=1.):
    """Preview the selected tracking/A* path; never cross an end or text corner."""
    end = path.L if stop_s is None else min(path.L, stop_s)
    s = float(np.clip(start_s, 0., end))
    poses, controls = [], []
    for _ in range(horizon + 1):
        x, y, th, speed = map(float, path.at(s))
        v = min(max(0., speed * speed_scale), max(0., end - s) / dt)
        th_next = float(path.at(min(s + .03, end))[2])
        distance = min(.03, end - s)
        w = wrap(th_next - th) / distance * v if distance > 1e-8 else 0.
        poses.append([x, y, wrap(th - math.atan(skid_comp * w))])
        controls.append([v, w])
        s = min(end, s + v * dt)
    return Reference(np.asarray(poses), np.asarray(controls[:-1]))


MPC_DEFAULTS = dict(horizon=15, prediction_dt=.1, q=[40., 40., 1.], r=[.1, .05],
                    rd=[.5, .1], terminal_scale=4., max_iterations=30,
                    max_solve_time=.015, ftol=1e-6)


def declare_mpc_parameters(node):
    for key, default in MPC_DEFAULTS.items():
        node.declare_parameter('mpc.' + key, default)


def mpc_from_parameters(get):
    return UnicycleMPC(u_max=get('u_max'), **{key: get('mpc.' + key) for key in MPC_DEFAULTS})


DIAGNOSTIC_COLUMNS = ['ctrl_solve_ms', 'ctrl_iterations', 'ctrl_cost', 'ctrl_status', 'ctrl_step_ms']


def diagnostics(controller, elapsed_ms):
    if isinstance(controller, UnicycleMPC):
        return [controller.solve_ms, controller.iterations, controller.cost, controller.status, elapsed_ms]
    return [elapsed_ms, 0, float('nan'), 'analytic', elapsed_ms]
