"""Cartographer 2D for MentorPi. Runs on robot (container). Hardware bringup must already be running.
ros2 launch carto.launch.py [config:=mentorpi_2d.lua] [load_state:=/path/map.pbstream for localization]"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def setup(context):
    cfg = LaunchConfiguration('config').perform(context)
    state = LaunchConfiguration('load_state').perform(context)
    args = ['-configuration_directory', HERE, '-configuration_basename', cfg]
    nodes = []
    if state:
        if cfg == 'mentorpi_2d.lua':
            cfg = 'mentorpi_2d_localization.lua'            # frozen map + pure-localization trimmer
        args = ['-configuration_directory', HERE, '-configuration_basename', cfg,
                '-load_state_filename', state, '-load_frozen_state', 'true']
        nodes.append(ExecuteProcess(                         # RViz '2D Pose Estimate' -> relocalize
            cmd=['python3', os.path.join(HERE, 'initpose_node.py'), '--ros-args', '-p', f'config:={cfg}'],
            output='screen'))
    return nodes + [
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen', arguments=args,
             remappings=[('scan', '/scan_raw'), ('imu', '/imu')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             # Pure localization still builds temporary live submaps internally.
             # Showing those can smear the saved map after a pickup/pose loss.
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0',
                        '-include_frozen_submaps', 'true',
                        '-include_unfrozen_submaps', 'false' if state else 'true']),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='mentorpi_2d.lua'),
        DeclareLaunchArgument('load_state', default_value=''),
        OpaqueFunction(function=setup),
    ])
