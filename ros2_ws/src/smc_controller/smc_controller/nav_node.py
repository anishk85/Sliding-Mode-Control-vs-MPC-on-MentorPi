"""SMC navigation node (Nav2-inspired): figure-8 tracking + A* rejoin (global) + recoveries + CBF safety.
Runs ON the robot. Diff-drive (vx, wz).

  TRACK  : SMC follows the reference by arc-length progress s_prog (forward only, never skips)
  LEAVE  : pushed > trigger_dev off the path, or path blocked within block_horizon -> remember s_left
  REJOIN : A* (lidar costmap, inflated, corridor-hugging) robot -> first free path point past the
           blockage (else s_left + margin); re-plan only when route blocked / robot off route / stall / end
           recoveries: rotate-in-place when route points away, wait when no route, re-plan on stall
  BACK   : on the path (< exit_dev) at/after the join point, heading aligned -> TRACK from join point
  SAFETY : CBF filter on the delay-predicted pose + hard stop < stop_r in front; e-stop on /smc/estop

Services ~/start ~/stop.  RViz: /smc/ref_path (green 8), /smc/route (orange A*), /smc/actual_path (red),
/smc/ref_pose (target), /smc/obstacles (lidar points in map), /smc/mode (String).
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformException, TransformListener

from .local_planner import AStarRejoin, RefPath, align_in_place, cbf_filter, predict_pose, route_needs_replan
from .localization_guard import LocalizationGuard
from .smc_law import Kanayama, UnicycleFBL, UnicyclePID, UnicycleSMC, rot, wrap
from .text_path import build_text_path
from .trajectory import Trajectory
from .mpc import (UnicycleMPC, declare_mpc_parameters, mpc_from_parameters,
                  path_reference, diagnostics, DIAGNOSTIC_COLUMNS)


def _opt_param(node, name, default):
    """parameter lookup tolerant of configs/harnesses without the (newer) parameter"""
    try:
        return node.g(name)
    except Exception:
        return default


def yaw_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavNode(Node):
    def __init__(self):
        super().__init__('smc_nav')
        P = self.declare_parameter
        P('map_frame', 'map'); P('base_frame', 'base_footprint')
        P('cmd_vel_topic', '/controller/cmd_vel'); P('scan_topic', '/scan_raw')
        P('controller', 'smc'); P('rate', 50.0)
        P('pose_timeout', 0.5); P('pose_abort', 1.0); P('pose_avg', 0.1)
        P('auto_recover', True)
        P('laps', 2.0); P('run_name', 'auto'); P('log_dir', os.path.expanduser('~/anish/runs'))
        P('traj.text', '')                # non-empty -> WRITE this text on the floor instead of the figure-8
        P('traj.letter_h', 0.5); P('traj.speed', 0.08); P('traj.corner_deg', 35.0)
        P('text.k0', 40.0)                # stronger lateral SMC gain for slow letter strokes (sim: 77% ink within 2 cm vs 55% at k0=10)
        P('traj.kind', 'figure8'); P('traj.size', 1.0); P('traj.period', 60.0); P('traj.ramp', 3.0)
        P('uni.k0', 10.0); P('uni.P', [0.6, 1.2]); P('uni.Q', [0.01, 0.03]); P('uni.phi', [0.1, 0.4])
        # ISMC (integral sliding surfaces, sim-tuned for robustness: battery/delay/side pull) and PID baseline
        P('ismc.k0', 20.0); P('ismc.P', [0.6, 1.2]); P('ismc.Q', [0.06, 0.25]); P('ismc.phi', [0.05, 0.3]); P('ismc.lam', [1.0, 2.0])
        P('pid.kp_x', 1.0); P('pid.ki_x', 0.1); P('pid.kp_y', 10.0); P('pid.ki_y', 0.5); P('pid.kp_th', 1.0); P('pid.kd_th', 0.0)
        P('fbl.l', 0.2); P('fbl.K', 1.2); P('fbl.Ki', 0.0)   # feedback linearization (CTC analogue), effort-matched to ISMC in sim
        P('anchor', [0.0, 0.0, 0.0, 0.0])  # [use(1/0), x, y, th]: reuse an EXACT previous reference (fair A/B comparison)
        P('kan.kx', 1.0); P('kan.ky', 20.0); P('kan.kth', 2.0)
        P('u_max', [0.25, 0.25, 0.8]); P('ff_gain', [0.87, 0.70, 0.93]); P('skid_comp', -0.17)
        P('delay_comp', 0.11)
        # planner / recoveries / safety
        P('plan.trigger_dev', 0.15)      # m off the 8 for trigger_time -> leave (push); smaller drift = SMC's job
        P('plan.trigger_time', 0.3)      # s the deviation must persist (debounce: wobble peaks do not trigger)
        P('plan.checkpoint_dev', 0.25)   # m: only a push this big returns to the exact checkpoint; smaller -> rejoin forward
        P('plan.block_horizon', 0.9)     # m of path ahead checked for obstacles
        P('plan.exit_dev', 0.08)         # m: back on the 8
        P('plan.lead', 0.35)             # m: reference target max ahead of robot
        P('plan.robot_r', 0.16); P('plan.margin', 0.14); P('plan.w_corr', 6.0)
        P('plan.obs_range', 3.0); P('plan.min_range', 0.15)
        P('plan.max_rejoin_s', 40.0)     # give up (stop) if rejoin takes longer
        P('cbf.D', 0.20); P('cbf.l', 0.10); P('cbf.gamma', 1.5); P('cbf.stop_r', 0.25)
        # actuation watchdog: motor board can silently stop obeying and keep its LAST speed
        P('watchdog.enable', True); P('watchdog.imu_topic', '/imu')
        P('watchdog.w_cmd', 0.30)        # rad/s commanded turn ...
        P('watchdog.w_min', 0.08)        # ... but gyro below this -> not obeying
        P('watchdog.still_v', 0.05)      # m/s moving while commanded still -> not obeying
        P('watchdog.time', 1.0)          # s the mismatch must last
        declare_mpc_parameters(self)
        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.dt = 1.0 / g('rate')
        if g('controller') == 'mpc':
            self.ctrl = mpc_from_parameters(g)
        elif g('controller') == 'kanayama':
            self.ctrl = Kanayama(g('kan.kx'), g('kan.ky'), g('kan.kth'), g('u_max'))
        elif g('controller') == 'pid':
            self.ctrl = UnicyclePID(g('pid.kp_x'), g('pid.ki_x'), g('pid.kp_y'), g('pid.ki_y'), g('pid.kp_th'), g('pid.kd_th'), g('u_max'))
        elif g('controller') == 'fbl':
            self.ctrl = UnicycleFBL(g('fbl.l'), g('fbl.K'), g('fbl.Ki'), g('u_max'))
        elif g('controller') == 'ismc':
            self.ctrl = UnicycleSMC(g('ismc.k0'), g('ismc.P'), g('ismc.Q'), g('ismc.phi'), g('u_max'), lam=g('ismc.lam'))
        else:
            self.ctrl = UnicycleSMC(g('uni.k0'), g('uni.P'), g('uni.Q'), g('uni.phi'), g('u_max'))
        self.traj = Trajectory(g('traj.kind'), g('traj.size'), g('traj.period'), 'tangent', g('traj.ramp'))
        self.duration = g('laps') * g('traj.period') + g('traj.ramp')
        self.astar = AStarRejoin(robot_r=g('plan.robot_r'), margin=g('plan.margin'), w_corr=g('plan.w_corr'))
        self.ff = np.array([g('ff_gain')[0], 1.0, g('ff_gain')[2]])
        self.u_max = np.asarray(g('u_max'), float)
        self.n_pred = int(round(g('delay_comp') / self.dt))
        self.n_avg = max(1, int(round(g('pose_avg') / self.dt)))

        self.tf = Buffer(); TransformListener(self.tf, self)
        self.pose = None; self.pose_time = None; self.pose_buf = []
        self.obs = np.zeros((0, 2)); self.scan = None; self.obs_time = 0.0
        self.running = False; self.csv = None
        self.paused = False; self.pause_started = None
        self.auto_resume = False
        self.return_to_checkpoint = False
        self.last_plan = -1.0
        self.data_wait_since = None

        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic'), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_path_pub = self.create_publisher(Path, '/smc/ref_path', latched)
        self.route_pub = self.create_publisher(Path, '/smc/route', latched)
        self.ink_pub = self.create_publisher(Marker, '/smc/ink', latched)                 # RViz: letters (green)
        self.act_path_pub = self.create_publisher(Path, '/smc/actual_path', 10)
        self.ref_pose_pub = self.create_publisher(PoseStamped, '/smc/ref_pose', 10)
        self.obs_pub = self.create_publisher(PointCloud, '/smc/obstacles', 5)
        self.mode_pub = self.create_publisher(String, '/smc/mode', 10)
        self.create_subscription(LaserScan, g('scan_topic'), lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.gyro_z, self.gyro_t, self.wd_turn, self.wd_still, self.wd_prev = 0.0, 0.0, 0.0, 0.0, None
        self.create_subscription(Imu, g('watchdog.imu_topic'), self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Empty, '/smc/estop', lambda _: self.stop('E-STOP'), 10)
        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/stop', self.srv_stop)
        self.create_service(Trigger, '~/pause', self.srv_pause)
        self.create_service(Trigger, '~/resume', self.srv_resume)
        self.guard = LocalizationGuard(self, self.tf, self.pause, self.wait_for_data)
        self.create_timer(self.dt, self.loop)
        self.create_timer(0.1, self.update_obstacles)
        self.get_logger().info(f"smc_nav ready: controller={g('controller')} traj={g('traj.kind')} size={g('traj.size')} "
                               f"period={g('traj.period')} laps={g('laps')}  call ~/start")

    # ------------------------------------------------------------------ sensing
    def read_pose(self):
        try:
            t = self.tf.lookup_transform(self.g('map_frame'), self.g('base_frame'), Time())
        except TransformException:
            return
        raw = np.array([t.transform.translation.x, t.transform.translation.y, yaw_q(t.transform.rotation)])
        self.pose_time = Time.from_msg(t.header.stamp)
        if self.guard.pose(raw, self.pose_time):
            self.pose_buf = []
        self.pose_buf = (self.pose_buf + [raw])[-self.n_avg:]
        b = np.array(self.pose_buf)
        yaw = raw[2] + np.mean(np.arctan2(np.sin(b[:, 2] - raw[2]), np.cos(b[:, 2] - raw[2])))
        self.pose = np.array([b[:, 0].mean(), b[:, 1].mean(), yaw])

    def _opt(self, name, default):
        """parameter lookup that tolerates harnesses/configs without the (newer) parameter"""
        try:
            return self.g(name)
        except (KeyError, Exception):
            return default

    def _on_imu(self, m):
        self.gyro_z, self.gyro_t = m.angular_velocity.z, time.time()

    def actuation_watchdog(self, u, p):
        """True if the motor board is not obeying (commanded turn but gyro ~0, or commanded still but moving)."""
        if not self.g('watchdog.enable'):
            return False
        dt = self.dt
        if time.time() - self.gyro_t < 0.5 and abs(u[2]) > self.g('watchdog.w_cmd') and abs(self.gyro_z) < self.g('watchdog.w_min'):
            self.wd_turn += dt
        else:
            self.wd_turn = 0.0
        # speed over a 0.5 s window (frame-to-frame differencing of ~1 cm pose jitter looks like 0.15 m/s)
        hist = (self.wd_prev if isinstance(self.wd_prev, list) else []) + [p[:2].copy()]
        self.wd_prev = hist[-25:]
        moving = 0.0
        if len(self.wd_prev) >= 25:
            moving = float(np.hypot(*(self.wd_prev[-1] - self.wd_prev[0]))) / (24 * dt)
        still_cmd = lambda q: abs(q[0]) < 0.01 and abs(q[2]) < 0.05          # truly still: no drive AND no turn
        prev_u = self.u_hist[-25] if len(self.u_hist) >= 25 else None      # allow ~0.5 s for the robot to stop
        if prev_u is not None and still_cmd(u) and all(still_cmd(q) for q in self.u_hist[-25:]) \
                and moving > self.g('watchdog.still_v'):
            self.wd_still += dt
        else:
            self.wd_still = 0.0
        return self.wd_turn > self.g('watchdog.time') or self.wd_still > self.g('watchdog.time')

    def pose_age(self):
        return 1e9 if self.pose_time is None else (self.get_clock().now() - self.pose_time).nanoseconds * 1e-9

    def update_obstacles(self):
        m = self.guard.validated_scan
        t = self.guard.validated_transform
        if m is None or t is None:
            return
        stamp = Time.from_msg(m.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if not 0 <= age <= self.g('localization.scan_timeout'):
            return
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > max(self.g('plan.min_range'), m.range_min)) & (r < min(self.g('plan.obs_range'), m.range_max))
        r, a = r[ok][::2], a[ok][::2]
        tx, ty, th = t.transform.translation.x, t.transform.translation.y, yaw_q(t.transform.rotation)
        xs, ys = r * np.cos(a), r * np.sin(a)
        c, s = math.cos(th), math.sin(th)
        self.obs = np.c_[tx + c * xs - s * ys, ty + s * xs + c * ys]
        self.obs_time = stamp.nanoseconds * 1e-9
        pc = PointCloud(); pc.header.frame_id = self.g('map_frame'); pc.header.stamp = self.get_clock().now().to_msg()
        pc.points = [Point32(x=float(x), y=float(y), z=0.05) for x, y in self.obs]
        self.obs_pub.publish(pc)

    # ------------------------------------------------------------------ helpers
    def _ps(self, x, y, th):
        p = PoseStamped(); p.header.frame_id = self.g('map_frame'); p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        return p

    def _path_msg(self, rp, step=3):
        m = Path(); m.header.frame_id = self.g('map_frame'); m.header.stamp = self.get_clock().now().to_msg()
        m.poses = [self._ps(rp.x[i], rp.y[i], rp.th[i]) for i in range(0, len(rp.x), step)]
        return m

    def _empty_path(self):
        m = Path(); m.header.frame_id = self.g('map_frame')
        m.header.stamp = self.get_clock().now().to_msg()
        return m

    def _ref_on(self, rp, s, v):
        x, y, th, _ = rp.at(s)
        _, _, th1, _ = rp.at(s + 0.03)
        return np.array([float(x), float(y), float(th)]), v, (float(th1) - float(th)) / 0.03 * v

    def _blocked(self, s0):
        if not len(self.obs):
            return False
        s = np.arange(s0, min(s0 + self.g('plan.block_horizon'), self.gpath.L), 0.05)
        if not len(s):
            return False
        x, y, _, _ = self.gpath.at(s)
        D = np.sqrt(((x[:, None] - self.obs[None, :, 0]) ** 2 + (y[:, None] - self.obs[None, :, 1]) ** 2).min(axis=1))
        return bool(D.min() < self.astar.infl)

    def _set_mode(self, mode, why=''):
        if mode != self.mode:
            self.get_logger().info(f'[{self.mode} -> {mode}] {why}')
            self.events.append((self.t_run(), mode, why))
        self.mode = mode
        self.mode_pub.publish(String(data=f'{mode} {why}'))

    def t_run(self):
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9 if self.t0 else 0.0

    # ------------------------------------------------------------------ run control
    def start(self):
        if self.running:
            return False, 'run already exists; navresume preserves it, navstop ends it'
        self.read_pose()
        if self.pose is None or not 0 <= self.pose_age() <= self.g('pose_timeout'):
            return False, 'no fresh pose - is Cartographer running?'
        if not self.guard.ready():
            return False, self.guard.reason
        origin = self.pose.copy()
        anc = _opt_param(self, 'anchor', [0.0, 0.0, 0.0, 0.0])
        if anc and float(anc[0]) > 0.5:                                   # same reference as a previous run
            a_xy = np.array([float(anc[1]), float(anc[2])])
            if np.hypot(*(origin[:2] - a_xy)) > 0.35:
                return False, f'robot is {np.hypot(*(origin[:2] - a_xy)):.2f} m from the anchor start - drive it there first'
            origin = np.array([a_xy[0], a_xy[1], float(anc[3])])
        self.origin = origin
        pd0, _ = self.traj.sample(self.g('traj.ramp') + 0.5)
        dth = origin[2] - pd0[2]
        R = rot(dth)
        p00 = self.traj.sample(0.0)[0]
        self.corners, self.ci, self.turning = [], 0, False
        if _opt_param(self, 'traj.text', ''):
            # WRITE TEXT: letters in the robot start frame (text runs along robot heading), corners = stop + turn
            tp = build_text_path(self.g('traj.text'), self.g('traj.letter_h'), corner_deg=self.g('traj.corner_deg'))
            Ro = rot(origin[2])[:2, :2]
            xyw = origin[:2] + tp['xy'] @ Ro.T
            self.gpath = RefPath(xyw, np.full(len(xyw), float(self.g('traj.speed'))))
            sc = np.r_[0.0, np.cumsum(np.hypot(np.diff(tp['xy'][:, 0]), np.diff(tp['xy'][:, 1])))]
            self.corners = [(0.0, wrap(tp['first_heading'] + origin[2]))] + \
                           [(float(sc[i]), wrap(h + origin[2])) for i, h in tp['corners']]
            self.ink = tp['ink']
            if self.g('controller') not in ('kanayama', 'mpc'):
                self.ctrl = UnicycleSMC(self.g('text.k0'), self.g('uni.P'), self.g('uni.Q'), self.g('uni.phi'), self.g('u_max'))
            mk = Marker(); mk.header.frame_id = self.g('map_frame'); mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = 'ink', 0, Marker.LINE_LIST, Marker.ADD
            mk.scale.x = 0.025; mk.color.g, mk.color.a = 0.9, 1.0; mk.pose.orientation.w = 1.0
            for i in range(len(xyw) - 1):
                if self.ink[i] and self.ink[i + 1]:
                    mk.points += [Point(x=float(xyw[i, 0]), y=float(xyw[i, 1]), z=0.03),
                                  Point(x=float(xyw[i + 1, 0]), y=float(xyw[i + 1, 1]), z=0.03)]
            self.ink_pub.publish(mk)
        else:
            ts = np.arange(0.0, self.duration, 0.02)
            xy, vel = [], []
            for t in ts:
                pd, pdd = self.traj.sample(t)
                q = origin[:2] + (R @ (pd - p00))[:2]
                xy.append(q); vel.append(math.hypot(pdd[0], pdd[1]))
            self.gpath = RefPath(np.array(xy), np.array(vel))
        self.ref_path_pub.publish(self._path_msg(self.gpath))
        self.route_pub.publish(self._empty_path())
        self.act = Path(); self.act.header.frame_id = self.g('map_frame')
        self.mode, self.s_prog, self.s_tgt = 'track', 0.0, 0.0
        self.s_left = self.s_join = self.route = None
        self.ok_cnt, self.rejoin_t0, self.u_hist, self.events = 0, None, [], []
        self.paused = False; self.pause_started = None; self.return_to_checkpoint = False
        self.last_plan = -1.0
        self.data_wait_since = None
        self.ctrl.reset()
        self.t0 = self.get_clock().now(); self.stale_since = None
        self.stats = dict(n=0, se2=0.0, emax=0.0, clr=np.inf, cbf=0, rejoins=0)
        rn = self.g('run_name')
        name = (rn if rn and rn != 'auto' else time.strftime('%Y%m%d_%H%M%S')) + f"_nav_{self.g('controller')}"
        os.makedirs(self.g('log_dir'), exist_ok=True)
        self.csv_path = os.path.join(self.g('log_dir'), name + '.csv')
        self.csv_f = open(self.csv_path, 'w', newline=''); self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['t', 'x', 'y', 'th', 'xd', 'yd', 'thd', 'ex', 'ey', 'eth', 'sx', 'sy', 'sth', 'vx', 'vy', 'wz',
                           'pose_age', 'mode', 's_prog', 'dev', 'clearance', 'cbf', 'n_obs'] + DIAGNOSTIC_COLUMNS)
        self.running = True
        self._set_mode('track', 'start')
        self.get_logger().info(f'START {name}  path {self.gpath.L:.1f} m  ANCHOR {self.origin[0]:.4f} {self.origin[1]:.4f} {self.origin[2]:.4f}')
        return True, f'started {name}'

    def stop(self, why):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
        if not self.running:
            return
        self.running = False
        self.paused = False
        self.guard.cancel_recovery()
        self._set_mode('stopped', why)
        if self.csv:
            self.csv_f.close(); self.csv = None
        st = self.stats
        rmse = math.sqrt(st['se2'] / st['n']) if st['n'] else float('nan')
        self.get_logger().info(
            f"STOP ({why})  progress {self.s_prog / self.gpath.L * 100:.0f}%  track-RMSE {rmse * 100:.1f} cm  "
            f"rejoins {st['rejoins']}  min clearance {st['clr']:.2f} m  CBF cycles {st['cbf']}  log={self.csv_path}")
        for t, m, w in self.events:
            self.get_logger().info(f'   event t={t:6.1f}s  -> {m:6s} {w}')

    def srv_start(self, req, res):
        res.success, res.message = self.start(); return res

    def srv_stop(self, req, res):
        self.stop('service'); res.success, res.message = True, 'stopped'; return res

    def wait_for_data(self, why):
        """Brief timestamp delay: zero output, retain mode, progress and A* route."""
        if not self.running or self.paused:
            return
        self.cmd_pub.publish(Twist()); self.u_hist = []
        if isinstance(self.ctrl, UnicycleMPC):
            self.ctrl.observe_applied(np.zeros(3))
        now = self.get_clock().now()
        if self.data_wait_since is None:
            self.data_wait_since = now
            self.get_logger().info(f'DATA WAIT (route retained): {why}')
        elif (now - self.data_wait_since).nanoseconds * 1e-9 > self.g('pose_abort'):
            self.pause('sensor/TF outage: ' + why)

    def end_data_wait(self):
        if self.data_wait_since is not None:
            self.t0 = self.t0 + (self.get_clock().now() - self.data_wait_since)
            self.data_wait_since = None

    def pause(self, why, auto=True):
        if not self.running:
            return
        self.cmd_pub.publish(Twist())
        if self.paused:
            return
        self.end_data_wait()
        self.paused = True
        self.auto_resume = auto and self.g('auto_recover')
        self.pause_started = self.get_clock().now()
        # s_prog is last confirmed path progress, never the new displaced pose.
        self.s_left = self.s_prog
        self.s_join = None; self.route = None; self.ok_cnt = 0
        self.return_to_checkpoint = True
        self.u_hist = []; self.pose_buf = []; self.ctrl.reset()
        self.route_pub.publish(self._empty_path())
        self._set_mode('localization_hold', f'{why}; original checkpoint s={self.s_left:.2f}; '
                       + ('automatic relocalization + return' if self.auto_resume else 'operator pause'))

    def srv_pause(self, req, res):
        res.success = self.running
        self.auto_resume = False
        self.pause('operator pause', auto=False)
        res.message = 'paused; original path retained' if res.success else 'no run to pause'
        return res

    def srv_resume(self, req, res):
        res.success = False
        if not self.running or not self.paused:
            res.message = 'no paused run; navgo starts a NEW path'
            return res
        self.read_pose()
        if not 0 <= self.pose_age() <= self.g('pose_timeout') or not self.guard.ready():
            res.message = 'cannot resume: ' + self.guard.reason
            return res
        now = self.get_clock().now()
        self.t0 = self.t0 + (now - self.pause_started)
        self.paused = False; self.pause_started = None
        self.u_hist = []; self.ctrl.reset()
        self.route = None; self.s_join = None; self.ok_cnt = 0
        self.rejoin_t0 = self.t_run(); self.last_plan = -1.0
        self.stats['rejoins'] += 1
        self._set_mode('rejoin', f'returning to ORIGINAL checkpoint s={self.s_left:.2f}')
        res.success, res.message = True, 'resumed: original path and checkpoint preserved'
        return res

    # ------------------------------------------------------------------ main loop
    def loop(self):
        self.read_pose()
        if not self.running:
            return
        if self.paused:
            self.cmd_pub.publish(Twist())
            if self.auto_resume:
                if self.guard.ready() and self.guard.stationary():
                    self.guard.cancel_recovery()
                    self.srv_resume(None, Trigger.Response())
                else:
                    self.guard.recover()
            return
        age = self.pose_age()
        if not 0 <= age <= self.g('pose_timeout'):
            return self.wait_for_data(f'pose age {age:.2f}s')
        if not self.guard.ready():
            return self.wait_for_data(self.guard.reason)
        self.stale_since = None
        p = self.pose
        if not 0 <= self.get_clock().now().nanoseconds * 1e-9 - self.obs_time <= self.g('localization.scan_timeout'):
            return self.wait_for_data('no fresh obstacle scan')
        self.end_data_wait()
        obs = self.obs
        gp = self.gpath

        # ---------------- state machine ----------------
        if not hasattr(self, 'corners'):
            self.corners, self.ci, self.turning = [], 0, False
        if self.mode == 'track':
            sp, d = gp.project(p[0], p[1], self.s_prog, win=0.5)
            while self.ci < len(self.corners) and self.corners[self.ci][0] < self.s_prog - 0.05:
                self.ci += 1                                        # corners skipped by a rejoin
            if self.ci < len(self.corners):
                sp = min(sp, self.corners[self.ci][0] + 0.005)        # text: no shortcut past the next corner
            # Signed lateral distance alone misses a pickup along the tangent
            # beyond the projection window. Check full distance before progress.
            px, py, _, _ = gp.at(sp)
            dev = math.hypot(p[0] - px, p[1] - py)
            self.dev_time = (getattr(self, 'dev_time', 0.0) + self.dt) if dev > self.g('plan.trigger_dev') else 0.0
            pushed, blocked = self.dev_time >= self.g('plan.trigger_time'), self._blocked(self.s_prog)
            if pushed or blocked:
                big = pushed and dev > self.g('plan.checkpoint_dev')
                # small drift/nudge: rejoin FORWARD from current progress (never drive back to a point behind us)
                self.s_left = self.s_prog if big or blocked else max(self.s_prog, sp)
                self.s_join, self.route = None, None
                self.return_to_checkpoint = big
                self.dev_time = 0.0
                self.rejoin_t0 = self.t_run(); self.stats['rejoins'] += 1
                self.last_plan = -1.0
                self._set_mode('rejoin', f"{'PUSHED %.2f m off' % dev if pushed else 'OBSTACLE on path'} at s={self.s_prog:.2f}")
            else:
                self.s_prog = max(self.s_prog, sp)
                if self.s_prog >= gp.L - 0.05 and self.ci >= len(self.corners):
                    return self.stop('done')
        if self.mode == 'rejoin':
            if self.t_run() - self.rejoin_t0 > self.g('plan.max_rejoin_s'):
                return self.pause('rejoin timeout; checkpoint retained')
            at_end = self.route is not None and self.s_tgt >= self.route.L - 0.05
            pts = self.act.poses[-40:]
            stalled = len(pts) >= 40 and math.hypot(pts[-1].pose.position.x - pts[0].pose.position.x,
                                                    pts[-1].pose.position.y - pts[0].pose.position.y) < 0.03
            if at_end and not self.return_to_checkpoint:
                sj_e, dj_e = gp.project(p[0], p[1], self.s_join or self.s_left, win=0.6)
                if abs(dj_e) < 0.15:
                    self.s_prog = self.s_tgt = sj_e; self.route = None
                    self._set_mode('track', f'route end, back on 8 at s={sj_e:.2f}')
            if self.mode == 'rejoin' and self.t_run() - self.last_plan >= 0.5 and (
                    self.route is None or route_needs_replan(self.route, p, obs, self.astar.infl) or at_end
                    or (stalled and self.t_run() - self.last_plan >= 2.0)):
                self.last_plan = self.t_run()
                t0 = time.time()
                checkpoint = np.asarray(gp.at(self.s_left)[:2], float)
                static_obs = self.guard.map_obstacles((p[:2] + checkpoint) / 2,
                                                      max(3.0, np.linalg.norm(p[:2] - checkpoint) + 2.0))
                plan_obs = np.vstack([obs, static_obs])
                r, sj = self.astar.plan(gp, p, self.s_left, plan_obs, s_hint=self.s_join,
                                        exact_join=self.return_to_checkpoint,
                                        back=0.35 if self.return_to_checkpoint else 0.0)
                ms = (time.time() - t0) * 1000
                if r is not None:
                    self.route, self.s_join = r, sj
                    sr, _ = r.project(p[0], p[1], 0.0, win=10)
                    self.s_tgt = sr + 0.3
                    self.route_pub.publish(self._path_msg(r, 2))
                    self.get_logger().info(f'A* route {r.L:.2f} m -> rejoin at s={sj:.2f} ({ms:.0f} ms)'
                                           + (' [stall re-plan]' if stalled else ''))
                else:
                    self.route = None  # do not keep following a now-blocked route
                    self.route_pub.publish(self._empty_path())
                    self.mode_pub.publish(String(data='rejoin WAITING: no free route (blocked)'))
            if self.mode == 'rejoin' and self.s_join is not None:
                if self.return_to_checkpoint:
                    sj_p = self.s_left
                    xj, yj, _, _ = gp.at(sj_p)
                    dj = math.hypot(p[0] - xj, p[1] - yj)
                else:
                    sj_p, dj = gp.project(p[0], p[1], self.s_join, win=0.6)
                head_ok = abs(wrap(p[2] - float(gp.at(sj_p)[2]))) < 0.44
                if sj_p >= self.s_join - 0.15 and abs(dj) < self.g('plan.exit_dev') and head_ok and not self._blocked(sj_p):
                    self.ok_cnt += 1
                    if self.ok_cnt > 15:
                        self.s_prog = self.s_tgt = sj_p; self.route = None; self.ok_cnt = 0
                        self.return_to_checkpoint = False
                        self.route_pub.publish(self._empty_path())
                        self._set_mode('track', f'REJOINED at s={sj_p:.2f} (left at {self.s_left:.2f})')
                else:
                    self.ok_cnt = 0

        # ---------------- reference ----------------
        if self.mode == 'rejoin' and self.route is None:
            # No collision-free return route: predictor/controller history must
            # not generate even a small motion while we wait and retry A*.
            self.cmd_pub.publish(Twist()); self.u_hist = []
            if isinstance(self.ctrl, UnicycleMPC):
                self.ctrl.observe_applied(np.zeros(3))
            return
        lead = self.g('plan.lead')
        if self.mode == 'track':
            vn = float(gp.at(self.s_prog)[3])
            # target advances at the PLANNED speed; may fall <=10 cm behind a robot that runs ahead (-> it slows down),
            # never more than `lead` ahead of a robot that lags (pushed back -> target waits). Old version dragged the
            # target forward with the robot -> no braking -> speed hunting (+35% speed, v saturating) on run plain_ismc_1.
            self.s_tgt = min(max(self.s_tgt + vn * self.dt, self.s_prog - 0.10), self.s_prog + lead)
            vr = float(gp.at(self.s_tgt)[3])
            if self.ci < len(self.corners):
                s_c = self.corners[self.ci][0]
                self.s_tgt = min(self.s_tgt, s_c)
                vr *= float(np.clip((s_c - self.s_prog) / 0.15, 0.0, 1.0))   # slow into the corner
                xc, yc, _, _ = gp.at(s_c)
                dc = math.hypot(p[0] - xc, p[1] - yc)
                # corner phases: 'approach' = go-to-point onto the corner, 'turn' = rotate in place to next stroke
                if self.turning == 'turn' or dc < 0.03:
                    self.turning = 'turn'
                elif self.s_prog >= s_c - 0.12 or dc < 0.10:
                    self.turning = 'approach'
                else:
                    self.turning = False
                self.corner_xy = (float(xc), float(yc))
            p_d, v_d, w_d = self._ref_on(gp, self.s_tgt, vr)
        elif self.route is not None:
            sr, _ = self.route.project(p[0], p[1], max(self.s_tgt - lead, 0.0), win=0.8)
            vn = float(self.route.at(self.s_tgt)[3])
            self.s_tgt = min(max(self.s_tgt + vn * self.dt, sr), sr + lead, self.route.L)
            p_d, v_d, w_d = self._ref_on(self.route, self.s_tgt, vn)
        else:
            p_d, v_d, w_d = p.copy(), 0.0, 0.0
        if self.g('skid_comp'):
            p_d[2] = wrap(p_d[2] - math.atan(self.g('skid_comp') * w_d))

        # ---------------- control ----------------
        p_ctrl = predict_pose(p, self.u_hist[-self.n_pred:] if self.n_pred else [], self.dt)
        control_started = time.perf_counter()
        if isinstance(self.ctrl, UnicycleMPC):
            rp = gp if self.mode == 'track' else self.route
            corner = self.corners[self.ci][0] if self.mode == 'track' and self.ci < len(self.corners) else None
            speed = float(rp.at(self.s_tgt)[3])
            preview = path_reference(rp, self.s_tgt, self.ctrl.horizon, self.ctrl.prediction_dt,
                                     self.g('skid_comp'), stop_s=corner,
                                     speed_scale=v_d / speed if speed > 1e-8 else 0.)
            u, e, s = self.ctrl.step(p_ctrl, p_d, v_d, w_d, 0.0, self.dt, reference=preview)
            if self.ctrl.failed:
                return self.stop('MPC ' + self.ctrl.status)
        else:
            u, e, s = self.ctrl.step(p_ctrl, p_d, v_d, w_d, 0.0, self.dt)
        control_ms = (time.perf_counter() - control_started) * 1000.
        if self.mode == 'track' and self.turning == 'approach' and self.ci < len(self.corners):
            dx, dy = self.corner_xy[0] - p[0], self.corner_xy[1] - p[1]
            dist, eb = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - p[2])
            if abs(eb) > 0.6:                                             # face the corner first
                u = np.array([0.0, 0.0, math.copysign(max(min(abs(1.5 * eb), 0.6), 0.18), eb)])
            else:                                                         # drive onto it, slowing down
                u = np.array([float(np.clip(0.8 * dist, 0.025, 0.08)) * math.cos(eb), 0.0, float(np.clip(1.5 * eb, -0.6, 0.6))])
        if self.mode == 'track' and self.turning == 'turn' and self.ci < len(self.corners):
            s_c, th_c = self.corners[self.ci]
            err = wrap(th_c - p[2])
            if abs(err) > 0.06:                                          # turn in place to the next stroke
                w_t = float(np.clip(1.5 * err, -0.6, 0.6))
                w_t = math.copysign(max(abs(w_t), 0.18), w_t)              # beat motor deadband
                u = np.array([0.0, 0.0, w_t])
            else:                                                         # aligned: next stroke
                self.ci += 1; self.turning = False
                self.s_prog = self.s_tgt = min(s_c + 0.01, gp.L)
                self.mode_pub.publish(String(data=f'track corner {self.ci}/{len(self.corners)} done'))
        if self.mode == 'rejoin' and self.route is not None:
            al = align_in_place(float(self.route.at(self.s_tgt)[2]), p[2])
            if al is not None:
                u = np.array([al[0], 0.0, al[1]])
            if self.return_to_checkpoint:
                xj, yj, thj, _ = gp.at(self.s_left)
                if math.hypot(p[0] - xj, p[1] - yj) < self.g('plan.exit_dev'):
                    # Arrived: turn to the original path heading BEFORE driving
                    # past the checkpoint. Otherwise a merge can miss it forever.
                    u = np.array([0.0, 0.0, np.clip(1.5 * wrap(thj - p[2]), -0.6, 0.6)])
        u = np.clip(u / self.ff, -self.u_max, self.u_max)
        v, w, act, dmin = cbf_filter(u, predict_pose(p, self.u_hist[-15:], self.dt), obs,
                                     l=self.g('cbf.l'), D=self.g('cbf.D'), gamma=self.g('cbf.gamma'), stop_r=self.g('cbf.stop_r'))
        u = np.array([v, 0.0, w])
        if self.actuation_watchdog(u, p):
            why = (f'turn cmd {u[2]:+.2f} rad/s but gyro {self.gyro_z:+.2f}' if self.wd_turn > self.g('watchdog.time')
                   else 'commanded still but robot moving')
            for _ in range(10):
                self.cmd_pub.publish(Twist())
            self.get_logger().error(f'ACTUATION FAULT: motor board not responding ({why}). Stopping. '
                                    'If wheels still turn: power off, check battery/board.')
            return self.stop('ACTUATION FAULT - motor board not obeying')
        self.u_hist = (self.u_hist + [u.copy()])[-30:]
        if isinstance(self.ctrl, UnicycleMPC):
            self.ctrl.observe_applied(u * self.ff)
        cmd = Twist(); cmd.linear.x, cmd.angular.z = float(u[0]), float(u[2])
        self.cmd_pub.publish(cmd)

        # ---------------- log / viz ----------------
        dev = abs(gp.project(p[0], p[1], self.s_prog if self.mode == 'track' else (self.s_join or self.s_left), win=0.8)[1])
        st = self.stats
        if self.mode == 'track':
            st['n'] += 1; st['se2'] += dev ** 2; st['emax'] = max(st['emax'], dev)
        st['clr'] = min(st['clr'], dmin); st['cbf'] += int(act)
        self.csv.writerow([f'{x:.5f}' if isinstance(x, float) else x for x in
                           [self.t_run(), *map(float, p), *map(float, p_d), *map(float, e), *map(float, s), *map(float, u),
                            age, self.mode, float(self.s_prog), float(dev), float(dmin if np.isfinite(dmin) else 9.9), int(act), len(obs)]]
                          + diagnostics(self.ctrl, control_ms))
        self.ref_pose_pub.publish(self._ps(*p_d))
        if int(self.t_run() / self.dt) % 5 == 0:
            self.act.poses.append(self._ps(*p)); self.act.header.stamp = self.get_clock().now().to_msg()
            self.act_path_pub.publish(self.act)


def main():
    rclpy.init()
    n = NavNode()
    # TransformListener uses a separate reentrant callback group: TF can now
    # arrive while A* runs. Control/services stay in the default serialized group.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(n)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.stop('shutdown'); n.guard.close()
        executor.shutdown(); n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
