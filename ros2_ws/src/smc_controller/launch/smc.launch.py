"""ros2 launch smc_controller smc.launch.py [controller:=smc|mpc|kanayama|pi] [traj:=figure8] [size:=0.5] [period:=30.0]
   [heading:=fixed|tangent] [laps:=2.0] [run_name:=test1]"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('smc_controller'), 'config', 'smc_params.yaml')
    args = {'drive': 'diff', 'controller': 'smc', 'traj': 'figure8', 'size': '1.0', 'period': '60.0',
            'heading': 'fixed', 'laps': '2.0', 'run_name': 'auto',
            'mpc_horizon': '15', 'mpc_dt': '0.1', 'mpc_budget': '0.015'}
    over = {'drive': L('drive'), 'controller': L('controller'), 'traj.kind': L('traj'), 'traj.size': L('size'),
            'traj.period': L('period'), 'traj.heading': L('heading'), 'laps': L('laps'),
            'run_name': L('run_name'), 'mpc.horizon': ParameterValue(L('mpc_horizon'), value_type=int),
            'mpc.prediction_dt': ParameterValue(L('mpc_dt'), value_type=float),
            'mpc.max_solve_time': ParameterValue(L('mpc_budget'), value_type=float)}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] +
        [Node(package='smc_controller', executable='smc_node', name='smc_controller',
              parameters=[params, over], output='screen')])
