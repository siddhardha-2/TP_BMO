#!/usr/bin/env python3
"""Shared launch helper for TP-BMO 6x6 m Gazebo Harmonic simulations.

Loads standalone worlds (`arena_6x6_single.sdf` or `arena_6x6_dual.sdf`) for
normal GUI/real-time runs, or renders `arena_6x6.sdf.xacro` with unthrottled
physics when `fast_sim:=true`.
"""

from __future__ import annotations

import os
import subprocess
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _render_xacro(xacro_path: str, mappings: dict) -> str:
    cmd = ['xacro', xacro_path]
    for k, v in mappings.items():
        cmd.append(f'{k}:={v}')
    res = subprocess.run(cmd, check=True, capture_output=True, text=True)
    return res.stdout


def build_launch_actions(context, fixed_scenario: str | None = None):
    scenario = fixed_scenario or LaunchConfiguration('scenario').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    fast_sim = LaunchConfiguration('fast_sim').perform(context).lower() == 'true'
    max_iters = int(LaunchConfiguration('max_iters').perform(context))
    seed = int(LaunchConfiguration('seed').perform(context))
    log_dir = LaunchConfiguration('log_dir').perform(context)
    noise_stddev = float(LaunchConfiguration('noise_stddev').perform(context))
    n_robots_ovr = int(LaunchConfiguration('n_robots').perform(context))
    r0_frac = float(LaunchConfiguration('r0_frac').perform(context))
    rmax_frac = float(LaunchConfiguration('rmax_frac').perform(context))
    step_override = float(LaunchConfiguration('step_override').perform(context))
    early_stop = int(LaunchConfiguration('early_stop_after_landed').perform(context))
    auto_shutdown = LaunchConfiguration('auto_shutdown').perform(context).lower() == 'true'

    desc_share = get_package_share_directory('tpbmo_description')
    swarm_share = get_package_share_directory('tpbmo_swarm')
    cfg_file = os.path.join(swarm_share, 'config', 'scenarios.yaml')

    with open(cfg_file, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    scen_cfg = cfg['scenarios'][scenario]
    sources = scen_cfg['sources']
    s1 = sources[0]
    s2 = sources[1] if len(sources) > 1 else {'x': -1.3, 'y': -1.1, 'intensity': 0.85, 'scale_a': 0.55}

    tmp_dir = Path(tempfile.mkdtemp(prefix=f'tpbmo_{scenario}_'))

    # Use standalone SDF world by default; render xacro only when fast_sim:=true
    standalone_world = Path(desc_share) / 'worlds' / f'arena_6x6_{scenario}.sdf'
    if not fast_sim and standalone_world.exists():
        world_file = standalone_world
    else:
        world_xacro = os.path.join(desc_share, 'worlds', 'arena_6x6.sdf.xacro')
        world_sdf = _render_xacro(world_xacro, {
            'scenario': scenario,
            'fast_sim': 'true' if fast_sim else 'false',
            's1_x': s1['x'],
            's1_y': s1['y'],
            's2_x': s2['x'],
            's2_y': s2['y'],
        })
        world_file = tmp_dir / f'arena_6x6_{scenario}.sdf'
        world_file.write_text(world_sdf, encoding='utf-8')

    gz_args = ['-r']
    if headless:
        gz_args.append('-s')
    gz_args.append(str(world_file))

    gz_proc = ExecuteProcess(
        cmd=['gz', 'sim', *gz_args],
        output='screen',
        name='gazebo_harmonic',
    )

    actions = [gz_proc]

    robot_xacro = os.path.join(desc_share, 'models', 'turtlebot_bfly', 'turtlebot_bfly.sdf.xacro')
    robot_names_all = cfg['robots']['names']
    colors_all = cfg['robots']['colors_rgba']
    default_poses = cfg['robots']['spawn_poses']
    scen_poses = scen_cfg.get('spawn_poses', default_poses)
    default_n = int(scen_cfg.get('n_robots', len(robot_names_all)))
    n_robots = n_robots_ovr if n_robots_ovr > 0 else default_n
    n_robots = max(1, min(n_robots, len(robot_names_all)))

    robot_names = robot_names_all[:n_robots]
    colors = colors_all[:n_robots]
    spawn_poses = (scen_poses if len(scen_poses) >= n_robots else default_poses)[:n_robots]

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/tpbmo/viz@std_msgs/msg/String]gz.msgs.StringMsg',
    ]
    bridge_remaps = []

    for i, rname in enumerate(robot_names):
        rx, ry, ryaw = spawn_poses[i]
        robot_sdf = _render_xacro(robot_xacro, {
            'robot_name': rname,
            'accent_color': colors[i],
            'scenario': scenario,
            'noise_stddev': noise_stddev,
            'noise_seed': seed + 100 * i,
            'sensor_rate': 25.0,
            's1_x': s1['x'],
            's1_y': s1['y'],
            's1_intensity': s1['intensity'],
            's1_a': s1['scale_a'],
            's2_x': s2['x'],
            's2_y': s2['y'],
            's2_intensity': s2['intensity'],
            's2_a': s2['scale_a'],
        })
        rfile = tmp_dir / f'{rname}.sdf'
        rfile.write_text(robot_sdf, encoding='utf-8')

        spawner = Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{rname}',
            output='screen',
            arguments=[
                '-file', str(rfile),
                '-name', rname,
                '-x', str(rx),
                '-y', str(ry),
                '-z', '0.002',
                '-Y', str(ryaw),
            ],
        )
        # Wait long enough for Gazebo GUI Ogre2 scene tree to attach so every robot is visible
        spawn_delay = 1.5 + 0.25 * i if headless else 4.0 + 0.45 * i
        actions.append(TimerAction(period=spawn_delay, actions=[spawner]))

        bridge_args.extend([
            f'/model/{rname}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/model/{rname}/world_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/model/{rname}/light_intensity@std_msgs/msg/Float64[gz.msgs.Double',
        ])
        bridge_remaps.extend([
            (f'/model/{rname}/cmd_vel', f'/{rname}/cmd_vel'),
            (f'/model/{rname}/world_odom', f'/{rname}/odom'),
            (f'/model/{rname}/light_intensity', f'/{rname}/light_intensity'),
        ])

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=bridge_args,
        remappings=bridge_remaps,
    )
    actions.append(TimerAction(period=1.0, actions=[bridge]))

    controller = Node(
        package='tpbmo_swarm',
        executable='tpbmo_controller',
        name='tpbmo_controller',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'config_file': cfg_file,
            'scenario': scenario,
            'max_iters': max_iters,
            'seed': seed,
            'log_dir': log_dir,
            'n_robots': n_robots,
            'early_stop_after_landed': early_stop,
            'noise_stddev': noise_stddev,
            'r0_frac': r0_frac,
            'rmax_frac': rmax_frac,
            'step_override': step_override,
            'max_linear_vel': 0.55,
            'max_angular_vel': 2.5,
            'step_timeout_sec': 5.0,
            'settle_sec': 0.16,
        }],
    )
    ctrl_delay = 3.5 if headless else (5.5 + 0.45 * n_robots)
    actions.append(TimerAction(period=ctrl_delay, actions=[controller]))

    if auto_shutdown:
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=controller,
                    on_exit=[Shutdown(reason='TP-BMO experiment finished cleanly')],
                )
            )
        )

    return actions


def common_launch_arguments(default_max_iters: str = '100', default_log_dir: str = '/home/siddhardha/Music/TP_BMO_WS/results/latest'):
    return [
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo Harmonic server headless (-s)'),
        DeclareLaunchArgument('fast_sim', default_value='false',
                              description='Run physics unthrottled (real_time_update_rate=0)'),
        DeclareLaunchArgument('max_iters', default_value=default_max_iters,
                              description='Maximum TP-BMO iterations'),
        DeclareLaunchArgument('seed', default_value='42',
                              description='Random seed'),
        DeclareLaunchArgument('log_dir', default_value=default_log_dir,
                              description='Directory to write CSV/JSON logs'),
        DeclareLaunchArgument('n_robots', default_value='-1',
                              description='Override number of TurtleBots (-1 uses scenario default)'),
        DeclareLaunchArgument('noise_stddev', default_value='0.0',
                              description='Gaussian noise stddev added by LightIntensityPlugin'),
        DeclareLaunchArgument('r0_frac', default_value='-1.0',
                              description='Override initial territory radius fraction of W'),
        DeclareLaunchArgument('rmax_frac', default_value='-1.0',
                              description='Override max territory radius fraction of W'),
        DeclareLaunchArgument('step_override', default_value='-1.0',
                              description='Override step size B_s (meters)'),
        DeclareLaunchArgument('early_stop_after_landed', default_value='5',
                              description='Stop after all robots stay landed for K steps (0 disables)'),
        DeclareLaunchArgument('auto_shutdown', default_value='true',
                              description='Shut down Gazebo when controller finishes'),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='single',
                              description='World scenario: single or dual'),
        *common_launch_arguments(),
        OpaqueFunction(function=lambda ctx: build_launch_actions(ctx)),
    ])
