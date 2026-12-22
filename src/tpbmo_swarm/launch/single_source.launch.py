#!/usr/bin/env python3
"""Launch the SINGLE-SOURCE 6x6 m Gazebo Harmonic world (arena_6x6_single.sdf)
with 3 TurtleBots running TP-BMO.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    launch_file = os.path.join(
        get_package_share_directory('tpbmo_swarm'), 'launch', 'tpbmo_sim.launch.py'
    )
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo Harmonic server headless (-s)'),
        DeclareLaunchArgument('fast_sim', default_value='false',
                              description='Run physics unthrottled (real_time_update_rate=0)'),
        DeclareLaunchArgument('max_iters', default_value='65',
                              description='Maximum TP-BMO iterations'),
        DeclareLaunchArgument('n_robots', default_value='3',
                              description='Number of TurtleBots to spawn'),
        DeclareLaunchArgument('seed', default_value='42',
                              description='Random seed'),
        DeclareLaunchArgument(
            'log_dir',
            default_value='/home/siddhardha/Music/TP_BMO_WS/results/gazebo_single_tpbmo',
            description='Directory to write CSV/JSON logs',
        ),
        DeclareLaunchArgument('auto_shutdown', default_value='false',
                              description='Shut down Gazebo when controller finishes'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                'scenario': 'single',
                'n_robots': LaunchConfiguration('n_robots'),
                'headless': LaunchConfiguration('headless'),
                'fast_sim': LaunchConfiguration('fast_sim'),
                'max_iters': LaunchConfiguration('max_iters'),
                'seed': LaunchConfiguration('seed'),
                'log_dir': LaunchConfiguration('log_dir'),
                'auto_shutdown': LaunchConfiguration('auto_shutdown'),
            }.items(),
        ),
    ])
