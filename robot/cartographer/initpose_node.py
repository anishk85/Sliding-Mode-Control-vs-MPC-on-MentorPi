#!/usr/bin/env python3
"""RViz '2D Pose Estimate' -> Cartographer relocalization (Nav2/AMCL-style click to localize).
On /initialpose: finish all ACTIVE trajectories, start a new one at the clicked pose
relative to the frozen map trajectory 0."""
import math
import os
import threading
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from cartographer_ros_msgs.srv import FinishTrajectory, GetTrajectoryStates, StartTrajectory
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ACTIVE = 0


class InitPose(Node):
    def __init__(self):
        super().__init__('carto_initpose')
        self.declare_parameter('config', 'mentorpi_2d_localization.lua')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('tracking_frame', 'imu_link')   # must match tracking_frame in the .lua
        self.tf = Buffer()
        self.reset_lock = threading.Lock()
        TransformListener(self.tf, self)
        cb = ReentrantCallbackGroup()
        self.states = self.create_client(GetTrajectoryStates, '/get_trajectory_states', callback_group=cb)
        self.finish = self.create_client(FinishTrajectory, '/finish_trajectory', callback_group=cb)
        self.start = self.create_client(StartTrajectory, '/start_trajectory', callback_group=cb)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_pose, 1, callback_group=cb)
        self.get_logger().info('ready: use RViz "2D Pose Estimate" to relocalize')

    def call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'{cli.srv_name} unavailable')
        return cli.call(req)   # sync call is safe: MultiThreadedExecutor + reentrant group

    def on_pose(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().error('initialpose must be in map frame'); return
        if not self.reset_lock.acquire(blocking=False):
            self.get_logger().warning('relocalization already in progress'); return
        try:
            self.relocalize(msg)
        finally:
            self.reset_lock.release()

    def relocalize(self, msg):
        p = msg.pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        self.get_logger().info(f'clicked base pose x={p.position.x:.2f} y={p.position.y:.2f} yaw={math.degrees(yaw):.0f} deg')
        # Cartographer's initial_pose is the TRACKING frame pose -> compose clicked base pose with base->tracking TF
        try:
            t = self.tf.lookup_transform(self.get_parameter('base_frame').value,
                                         self.get_parameter('tracking_frame').value, Time())
        except Exception as e:
            self.get_logger().error(f'no base->tracking TF ({e}); not relocalizing'); return
        o = t.transform
        oyaw = 2 * math.atan2(o.rotation.z, o.rotation.w)
        c, sn = math.cos(yaw), math.sin(yaw)
        p.position.x += c * o.translation.x - sn * o.translation.y
        p.position.y += sn * o.translation.x + c * o.translation.y
        p.position.z = 0.0
        ty = yaw + oyaw
        p.orientation.x = p.orientation.y = 0.0
        p.orientation.z, p.orientation.w = math.sin(ty / 2), math.cos(ty / 2)
        self.get_logger().info(f'-> tracking frame yaw={math.degrees(ty):.0f} deg (offset {math.degrees(oyaw):.0f})')
        try:
            st = self.call(self.states, GetTrajectoryStates.Request()).trajectory_states
            for tid, s in zip(st.trajectory_id, st.trajectory_state):
                if s == ACTIVE:
                    res = self.call(self.finish, FinishTrajectory.Request(trajectory_id=tid))
                    if res.status.code != 0:
                        raise RuntimeError(res.status.message)
                    self.get_logger().info(f'finished trajectory {tid}')
            req = StartTrajectory.Request()
            req.configuration_directory = HERE
            req.configuration_basename = self.get_parameter('config').value
            req.use_initial_pose = True
            req.initial_pose = p
            req.relative_to_trajectory_id = 0          # frozen map
            res = self.call(self.start, req)
            if res.status.code != 0:
                raise RuntimeError(res.status.message)
            self.get_logger().info(f'started trajectory {res.trajectory_id}: {res.status.message}')
        except Exception as e:
            self.get_logger().error(f'relocalize failed: {e}')


def main():
    rclpy.init()
    ex = MultiThreadedExecutor()
    ex.add_node(InitPose())
    ex.spin()


if __name__ == '__main__':
    main()
