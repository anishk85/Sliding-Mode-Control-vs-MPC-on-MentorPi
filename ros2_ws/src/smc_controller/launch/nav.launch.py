"""ros2 launch smc_controller nav.launch.py [controller:=smc|mpc|kanayama] [size:=1.0] [period:=60.0] [laps:=2.0] [run_name:=x] [trigger_dev:=0.15]
   trigger_dev:=99 disables push-rejoin (controller-only disturbance tests; obstacle/CBF safety stays on)
Selectable tracker + A* rejoin + recoveries + CBF safety."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = {'anchor': '[0.0, 0.0, 0.0, 0.0]', 'text': '', 'letter_h': '0.5', 'controller': 'smc', 'size': '1.0', 'period': '60.0', 'laps': '2.0', 'run_name': 'auto', 'trigger_dev': '0.15'}
    args.update(mpc_horizon='15', mpc_dt='0.1', mpc_budget='0.015')
    over = {'anchor': L('anchor'), 'traj.text': L('text'), 'traj.letter_h': ParameterValue(L('letter_h'), value_type=float), 'controller': L('controller'), 'traj.size': ParameterValue(L('size'), value_type=float), 'traj.period': ParameterValue(L('period'), value_type=float),
            'laps': ParameterValue(L('laps'), value_type=float), 'run_name': L('run_name'),
            'plan.trigger_dev': ParameterValue(L('trigger_dev'), value_type=float),
            'mpc.horizon': ParameterValue(L('mpc_horizon'), value_type=int),
            'mpc.prediction_dt': ParameterValue(L('mpc_dt'), value_type=float),
            'mpc.max_solve_time': ParameterValue(L('mpc_budget'), value_type=float)}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] +
                             [Node(package='smc_controller', executable='smc_nav', name='smc_nav',
                                   parameters=[over], output='screen')])
