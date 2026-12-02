"""SMC trajectory tracking node. Runs ON the robot.

Feedback : TF map -> base_footprint (Cartographer lidar+IMU fusion)   [pose_source=tf]
           or nav_msgs/Odometry topic                                [pose_source=odom]
Output   : geometry_msgs/Twist on /controller/cmd_vel (mecanum: vx, vy, wz)
Control  : diff: smc | kanayama | mpc; holonomic: smc | pi

Services : ~/start  ~/stop   (std_srvs/Trigger)
E-stop   : any message on /smc/estop (std_msgs/Empty)  -> stop + zero cmd
Safety   : pose timeout, max tracking error, max distance from start, duration limit
Logging  : CSV per run in log_dir  +  ~/debug Float64MultiArray for PlotJuggler
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Empty, Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .smc_law import SMC, Kanayama, PIBaseline, UnicycleSMC, rot, wrap
from .trajectory import Trajectory
from .localization_guard import LocalizationGuard
from .mpc import (UnicycleMPC, declare_mpc_parameters, mpc_from_parameters,
                  time_reference, diagnostics, DIAGNOSTIC_COLUMNS)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SMCNode(Node):
    def __init__(self):
        super().__init__('smc_controller')
        P = self.declare_parameter
        P('pose_source', 'tf')                 # tf | odom
        P('map_frame', 'map')
        P('base_frame', 'base_footprint')
        P('odom_topic', '/odom')
        P('cmd_vel_topic', '/controller/cmd_vel')
        P('drive', 'diff')                     # diff (vx + wz only, no strafe) | holonomic (mecanum vx, vy, wz)
        P('controller', 'smc')                 # diff: smc | kanayama | mpc; holonomic: smc | pi
        P('rate', 50.0)
        P('pose_timeout', 0.3)                 # pose older than this -> hold zero velocity this cycle
        P('pose_abort', 1.0)                   # pose stale continuously this long -> abort run
        P('duration', 60.0)
        P('laps', 0.0)                         # >0: stop after N periods (overrides duration)
        P('max_error', 0.40)                   # m: tracking error -> abort
        P('max_radius', 2.0)                   # m from start pose -> abort
        P('autostart', False)
        P('run_name', 'auto')
        P('log_dir', os.path.expanduser('~/anish/runs'))
        P('traj.kind', 'figure8')
        P('traj.size', 0.5)
        P('traj.period', 30.0)
        P('traj.heading', 'fixed')
        P('traj.ramp', 3.0)
        P('lam', [1.0, 1.0, 1.0])
        P('k', [0.05, 0.05, 0.1])
        P('eta', [0.5, 0.5, 0.8])
        P('phi', [0.05, 0.05, 0.1])
        P('skid_comp', 0.0)                   # diff: lateral skid vy = k*v*w (fit: -0.17) -> heading ref offset -atan(k*w_d)
        P('uni.k0', 6.0)                      # diff SMC: lateral error -> heading surface gain
        P('uni.P', [1.0, 0.8])                 # diff SMC: proportional reaching [s1 along, s2 heading]
        P('uni.Q', [0.01, 0.03])               # diff SMC: switching gain [m/s, rad/s]
        P('uni.phi', [0.08, 0.4])             # diff SMC: boundary layer
        P('kan.kx', 1.0)
        P('kan.ky', 20.0)
        P('kan.kth', 2.0)
        P('pi.kp', [1.0, 1.0, 1.0])
        P('pi.ki', [0.2, 0.2, 0.2])
        P('u_max', [0.25, 0.25, 0.8])
        P('ff_gain', [1.0, 1.0, 1.0])     # measured actual/commanded speed per body axis; cmd /= gain
        P('deadband', [0.0, 0.0, 0.0])    # per-axis static deadband added to nonzero cmds (mecanum strafe slip)
        P('pose_avg', 0.0)                # s: moving-average window on TF pose (0.1 = one lidar scan, kills 10 Hz sawtooth)
        P('delay_comp', 0.0)              # s: predict pose ahead by this much using unapplied commands (0 = off)
        P('int_limit', [0.3, 0.3, 0.5])
        declare_mpc_parameters(self)
        g = lambda n: self.get_parameter(n).value
        self.g = g

        self.ctrl_name = g('controller')
        self.diff = g('drive') == 'diff'
        if self.diff:
            if self.ctrl_name == 'mpc':
                self.ctrl = mpc_from_parameters(g)
            elif self.ctrl_name == 'kanayama':
                self.ctrl = Kanayama(g('kan.kx'), g('kan.ky'), g('kan.kth'), g('u_max'))
            else:
                self.ctrl_name = 'smc'
                self.ctrl = UnicycleSMC(g('uni.k0'), g('uni.P'), g('uni.Q'), g('uni.phi'), g('u_max'))
            heading = 'tangent'                           # nonholonomic: must face along the path
        else:
            heading = g('traj.heading')
            if self.ctrl_name == 'mpc':
                raise ValueError('controller=mpc supports drive=diff only; holonomic MPC is not implemented')
            if self.ctrl_name == 'pi':
                self.ctrl = PIBaseline(g('pi.kp'), g('pi.ki'), g('u_max'), g('int_limit'))
            else:
                self.ctrl = SMC(g('lam'), g('k'), g('eta'), g('phi'), g('u_max'), g('int_limit'))
        self.traj = Trajectory(g('traj.kind'), g('traj.size'), g('traj.period'), heading, g('traj.ramp'))
        self.vd_prev = None
        self.dt = 1.0 / g('rate')
        self.ff_gain = np.maximum(np.asarray(g('ff_gain'), float), 0.2)
        self.u_max = np.asarray(g('u_max'), float)
        self.deadband = np.asarray(g('deadband'), float)
        self.n_pred = int(round(g('delay_comp') / self.dt))
        self.u_hist = []
        self.n_avg = max(1, int(round(g('pose_avg') / self.dt)))
        self.pose_buf = []
        self.duration = g('laps') * g('traj.period') + g('traj.ramp') if g('laps') > 0 else g('duration')

        self.pose = None
        self.pose_time = None
        self.origin = None
        self.t0 = None
        self.running = False
        self.csv = None
        self.stats = None

        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic'), 10)
        self.dbg_pub = self.create_publisher(Float64MultiArray, '~/debug', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_path_pub = self.create_publisher(Path, '/smc/ref_path', latched)    # RViz: full reference (green)
        self.act_path_pub = self.create_publisher(Path, '/smc/actual_path', 10)      # RViz: driven trail (red)
        self.ref_pose_pub = self.create_publisher(PoseStamped, '/smc/ref_pose', 10)  # RViz: moving target arrow
        self.act_path = None
        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/stop', self.srv_stop)
        self.create_subscription(Empty, '/smc/estop', lambda _: self.stop('E-STOP'), 10)

        if g('pose_source') == 'odom':
            self.create_subscription(Odometry, g('odom_topic'), self.on_odom, qos_profile_sensor_data)
        else:
            self.tf_buf = Buffer()
            self.tf_lis = TransformListener(self.tf_buf, self)
            self.guard = LocalizationGuard(self, self.tf_buf, self.localization_fault)
        self.create_timer(self.dt, self.loop)
        self.get_logger().info(
            f"ready: controller={self.ctrl_name} pose={g('pose_source')} traj={g('traj.kind')} "
            f"size={g('traj.size')} period={g('traj.period')} heading={g('traj.heading')} "
            f"duration={self.duration:.0f}s. call ~/start")

    # ---------- pose ----------
    def localization_fault(self, reason):
        if self.running:
            self.stop('localization: ' + reason + '; use smc_nav for checkpoint recovery')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = np.array([p.position.x, p.position.y, yaw_from_quat(p.orientation)])
        self.pose_time = self.get_clock().now()

    def read_tf(self):
        try:
            t = self.tf_buf.lookup_transform(self.g('map_frame'), self.g('base_frame'), Time())
        except TransformException:
            return
        tr, q = t.transform.translation, t.transform.rotation
        raw = np.array([tr.x, tr.y, yaw_from_quat(q)])
        self.pose_time = Time.from_msg(t.header.stamp)
        if self.guard.pose(raw, self.pose_time):
            self.pose_buf = []
        self.pose_buf.append(raw)
        self.pose_buf = self.pose_buf[-self.n_avg:]
        b = np.array(self.pose_buf)
        yaw = raw[2] + np.mean(np.arctan2(np.sin(b[:, 2] - raw[2]), np.cos(b[:, 2] - raw[2])))   # wrap-safe mean
        self.pose = np.array([b[:, 0].mean(), b[:, 1].mean(), yaw])

    def pose_age(self):
        if self.pose_time is None:
            return 1e9
        return (self.get_clock().now() - self.pose_time).nanoseconds * 1e-9

    def _ps(self, x, y, th):
        ps = PoseStamped()
        ps.header.frame_id = self.g('map_frame')
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        return ps

    def ref(self, t):
        """world reference p_d, p_d_dot; trajectory rotated so its start heading = robot start heading."""
        pd, pdd = self.traj.sample(t)
        R = rot(self.dth0)
        p_d = np.array([*(self.origin[:2] + (R @ (pd - self.pd0))[:2]), wrap(pd[2] + self.dth0)])
        return p_d, R @ pdd

    def publish_ref_path(self):
        path = Path()
        path.header.frame_id = self.g('map_frame')
        path.header.stamp = self.get_clock().now().to_msg()
        for t in np.arange(0.0, self.duration, 0.1):
            q, _ = self.ref(t)
            path.poses.append(self._ps(q[0], q[1], q[2]))
        self.ref_path_pub.publish(path)
        self.act_path = Path()
        self.act_path.header.frame_id = self.g('map_frame')

    # ---------- run control ----------
    def start(self):
        if self.running:
            return False, 'already running; start cannot re-anchor an active trajectory'
        if self.g('pose_source') == 'tf':
            self.read_tf()
            if not self.guard.ready():
                return False, self.guard.reason
        if self.pose is None or not 0 <= self.pose_age() <= self.g('pose_timeout'):
            return False, f'no fresh pose (age {self.pose_age():.2f}s) - is Cartographer running?'
        self.origin = self.pose.copy()
        self.t0 = self.get_clock().now()
        self.ctrl.reset()
        self.u_hist = []
        self.vd_prev = None
        # align at a time where the reference already moves (tangent heading undefined at t=0 during ramp)
        self.pd0, _ = self.traj.sample(self.g('traj.ramp') + 0.5)
        self.pd0[:2] = self.traj.sample(0.0)[0][:2]
        self.dth0 = self.origin[2] - self.pd0[2]
        rn = self.g('run_name')
        name = rn if rn and rn != 'auto' else time.strftime('%Y%m%d_%H%M%S')
        name = f"{name}_{self.ctrl_name}_{self.g('traj.kind')}"
        os.makedirs(self.g('log_dir'), exist_ok=True)
        self.csv_path = os.path.join(self.g('log_dir'), name + '.csv')
        self.csv_f = open(self.csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['t', 'x', 'y', 'th', 'xd', 'yd', 'thd', 'ex', 'ey', 'eth',
                           'sx', 'sy', 'sth', 'vx', 'vy', 'wz', 'pose_age'] + DIAGNOSTIC_COLUMNS)
        self.stats = {'n': 0, 'se2': 0.0, 'emax': 0.0, 'du': 0.0, 'u_prev': None}
        self.stale_since = None
        self.n_stale = 0
        self.running = True
        self.publish_ref_path()
        self.get_logger().info(f'START {name}  origin={np.round(self.origin, 3).tolist()}')
        return True, f'started {name}'

    def stop(self, why):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
        if not self.running:
            return
        self.running = False
        if self.csv:
            self.csv_f.close()
            self.csv = None
        st = self.stats
        if st and st['n']:
            rmse = math.sqrt(st['se2'] / st['n'])
            self.get_logger().info(
                f"STOP ({why})  samples={st['n']}  pos RMSE={rmse*100:.1f} cm  max={st['emax']*100:.1f} cm  "
                f"control TV={st['du']:.2f}  stale-pose cycles={self.n_stale}  log={self.csv_path}")
        else:
            self.get_logger().info(f'STOP ({why})')

    def srv_start(self, req, res):
        res.success, res.message = self.start()
        return res

    def srv_stop(self, req, res):
        self.stop('service')
        res.success, res.message = True, 'stopped'
        return res

    # ---------- loop ----------
    def loop(self):
        if self.g('pose_source') == 'tf':
            self.read_tf()
        if self.g('autostart') and not self.running and self.t0 is None and self.pose is not None:
            self.start()
        if not self.running:
            return
        if self.g('pose_source') == 'tf' and not self.guard.ready():
            return self.localization_fault(self.guard.reason)
        age = self.pose_age()
        if not 0 <= age <= self.g('pose_timeout'):
            now = self.get_clock().now()
            if self.stale_since is None:
                self.stale_since = now
            stale = (now - self.stale_since).nanoseconds * 1e-9
            if stale > self.g('pose_abort'):
                return self.stop(f'pose lost {stale:.1f}s (age {age:.2f}s) - check lidar / Cartographer')
            self.cmd_pub.publish(Twist())          # hold still until pose is fresh again
            if isinstance(self.ctrl, UnicycleMPC):
                self.ctrl.observe_applied(np.zeros(3))
            self.n_stale += 1
            return
        if self.stale_since is not None:          # pause reference while robot waited for pose
            self.t0 = self.t0 + (self.get_clock().now() - self.stale_since)
        self.stale_since = None
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        if t > self.duration:
            return self.stop('done')

        p_d, p_d_dot = self.ref(t)

        # delay compensation: roll the (old) measured pose forward with commands the robot has not executed yet
        p_ctrl = self.pose.copy()
        for u_old in self.u_hist:
            p_ctrl = p_ctrl + rot(p_ctrl[2]) @ (u_old * self.ff_gain) * self.dt
        control_started = time.perf_counter()
        if self.diff:
            v_d = math.cos(p_d[2]) * p_d_dot[0] + math.sin(p_d[2]) * p_d_dot[1]   # forward ref speed
            w_d = p_d_dot[2]
            k_sk = self.g('skid_comp')
            if k_sk:
                p_d = p_d.copy(); p_d[2] = wrap(p_d[2] - math.atan(k_sk * w_d))   # nose into turn vs skid
            vd_dot = 0.0 if self.vd_prev is None else (v_d - self.vd_prev) / self.dt
            self.vd_prev = v_d
            if isinstance(self.ctrl, UnicycleMPC):
                preview = time_reference(self.ref, t, self.ctrl.horizon, self.ctrl.prediction_dt,
                                         self.duration, k_sk)
                u, e, s = self.ctrl.step(p_ctrl, p_d, v_d, w_d, vd_dot, self.dt, reference=preview)
                if self.ctrl.failed:
                    return self.stop('MPC ' + self.ctrl.status)
            else:
                u, e, s = self.ctrl.step(p_ctrl, p_d, v_d, w_d, vd_dot, self.dt)
        else:
            u, e, s = self.ctrl.step(p_ctrl, p_d, p_d_dot, self.dt)
        control_ms = (time.perf_counter() - control_started) * 1000.
        u = u / self.ff_gain                                        # speed-ratio compensation
        u = u + np.sign(u) * self.deadband * (np.abs(u) > 0.005)   # deadband compensation
        u = np.clip(u, -self.u_max, self.u_max)
        if isinstance(self.ctrl, UnicycleMPC):
            self.ctrl.observe_applied(u * self.ff_gain)
        if self.n_pred:
            self.u_hist.append(u.copy())
            self.u_hist = self.u_hist[-self.n_pred:]
        epos = math.hypot(e[0], e[1])
        if epos > self.g('max_error'):
            return self.stop(f'tracking error {epos:.2f} m > max_error')
        if math.hypot(*(self.pose[:2] - self.origin[:2])) > self.g('max_radius'):
            return self.stop('left safety radius')

        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = float(u[0]), float(u[1]), float(u[2])
        self.cmd_pub.publish(cmd)

        st = self.stats
        st['n'] += 1
        st['se2'] += epos ** 2
        st['emax'] = max(st['emax'], epos)
        if st['u_prev'] is not None:
            st['du'] += float(np.abs(u - st['u_prev']).sum())   # total variation = chattering measure
        st['u_prev'] = u.copy()
        row = [t, *self.pose, *p_d, *e, *s, *u, age]
        self.csv.writerow([f'{v:.5f}' for v in row] + diagnostics(self.ctrl, control_ms))
        self.dbg_pub.publish(Float64MultiArray(data=[float(v) for v in row]))
        self.ref_pose_pub.publish(self._ps(p_d[0], p_d[1], p_d[2]))
        if st['n'] % 5 == 0:   # trail at 10 Hz
            self.act_path.poses.append(self._ps(*self.pose))
            self.act_path.header.stamp = self.get_clock().now().to_msg()
            self.act_path_pub.publish(self.act_path)


def main():
    rclpy.init()
    node = SMCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop('shutdown')
        if hasattr(node, 'guard'):
            node.guard.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
