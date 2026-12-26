#!/usr/bin/env python3
"""
Launch localization and SLAM for LeKiwi.

mission controls which backend is used:
    not set + no map_name — slam_toolbox mapping from scratch + map_saver_node
    not set + map_name    — nav2_map_server + AMCL (auto-detected)
    map                   — slam_toolbox mapping from scratch + map_saver_node
    slam + map_name       — slam_toolbox localization on existing map (can extend it)
    amcl + map_name       — nav2_map_server + AMCL (static map, no extension)

Invoked from navigation.launch.py.

Launch arguments:
    mission      map | slam | amcl  (default: auto-detected from map_name)
    map_name     subdirectory name under maps/ (optional; triggers AMCL when mission is not set)
    use_sim_time true | false  (default: false)
"""

import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare
from lekiwi_control.service_events import public_service_events
import yaml


def _read_start_pose(path):
    """Return [x, y, theta] from a starting_pose.yaml, or None if there is no file."""
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            pose = yaml.safe_load(f)
        values = [float(pose[key]) for key in ('x', 'y', 'theta')]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('values must be finite')
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError(
            f'[slam.launch.py] Invalid {path}: it needs numbers x, y and theta '
            f'({type(error).__name__}).'
        ) from error
    return values


def check_mission(mission, map_name, maps_dir=None):
    """
    Validate mission prerequisites before launching processes.

    Check that the mission can start; lekiwi.launch.py also calls this before starting
    anything.

    Return (mission, map_file, start_pose). map_file is the pose graph path without extension
    for slam, the map yaml path for amcl and None for map. An empty mission means amcl when
    map_name is set, map otherwise.
    """
    if mission not in ('', 'map', 'slam', 'amcl'):
        raise RuntimeError(
            f"[slam.launch.py] Unknown mission '{mission}'. " 'Valid values: map, slam, amcl.'
        )
    # Preserve the current default behavior when mission is not explicitly set.
    if not mission:
        mission = 'amcl' if map_name else 'map'
    if mission == 'map':
        return mission, None, None
    if not map_name:
        raise RuntimeError(f'[slam.launch.py] mission:={mission} requires map_name to be set.')

    if maps_dir is None:
        # realpath resolves the --symlink-install symlink to the source tree, so this
        # always points at the real maps/ directory rather than the install/build tree.
        maps_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'maps'
        )
    map_dir = os.path.join(maps_dir, map_name)
    files = sorted(os.listdir(map_dir)) if os.path.isdir(map_dir) else []
    if mission == 'slam':
        # The stem may not be 'map'.
        found = [f for f in files if f.endswith('.posegraph')]
        if not found:
            raise RuntimeError(
                f'[slam.launch.py] No .posegraph file found in maps/{map_name}/ '
                f'for slam_toolbox localization. '
                'Run mission:=map first to build and save the map.'
            )
        map_file = os.path.join(map_dir, os.path.splitext(found[0])[0])
    else:
        found = [f for f in files if f.endswith('.yaml') and not f.startswith('starting_pose')]
        if not found:
            raise RuntimeError(
                f'[slam.launch.py] No map .yaml file found in maps/{map_name}/ for AMCL. '
                'Run mission:=map first to build and save the map.'
            )
        map_file = os.path.join(map_dir, found[0])
    return mission, map_file, _read_start_pose(os.path.join(map_dir, 'starting_pose.yaml'))


def launch_setup(context, *args, **kwargs):
    """Build the slam_toolbox or map_server+AMCL nodes for the selected mission."""
    use_sim_time = IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)
    mission = LaunchConfiguration('mission').perform(context)
    map_name = LaunchConfiguration('map_name').perform(context)

    mission, map_file, start_pose = check_mission(mission, map_name)

    # /localization_state: both localisers need it, and slam_toolbox can switch to one at run time.
    monitor = Node(
        package='lekiwi_navigation',
        executable='localization_monitor_node',
        name='localization_monitor_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'map_frame': f"{LaunchConfiguration('frame_prefix').perform(context)}map"}],
    )

    # Translate the user-facing mission to the internal backend/mode.
    if mission == 'map':
        slam_mode = 'map'
    elif mission == 'slam':
        slam_mode = 'localize'
    else:
        slam_mode = 'amcl'

    pkg_nav = FindPackageShare('lekiwi_navigation').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)

    if slam_mode in ('map', 'localize'):
        # ── slam_toolbox ────────────────────────────────────────────────────
        slam_params = PathJoinSubstitution(
            [
                FindPackageShare('lekiwi_navigation'),
                'config',
                'nav2',
                'slam_toolbox.yaml',
            ]
        )

        # Set here rather than in slam_toolbox.yaml since all three depend on
        # slam_mode/map_name, only known at launch time.
        _st_mode = {'map': 'mapping', 'localize': 'localization'}
        extra_params = {
            'use_sim_time': use_sim_time,
            'mode': _st_mode[slam_mode],
            # No bond until the apt package has slam_toolbox#921; then set True and drop
            # bond_timeout.
            'use_lifecycle_manager': False,
        }
        extra_params.update(
            {
                'odom_frame': f'{prefix}odom',
                'map_frame': f'{prefix}map',
                'base_frame': f'{prefix}base_footprint',
            }
        )

        if slam_mode == 'localize':
            extra_params['map_file_name'] = map_file

            if start_pose:
                extra_params['map_start_pose'] = start_pose

        actions = [
            LifecycleNode(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                namespace='',
                output='screen',
                parameters=[slam_params, extra_params],
                # slam_toolbox publishes the absolute /map, /map_metadata and /diagnostics;
                # relative
                # names are the same topics at the root and this robot's own under a namespace.
                remappings=[
                    ('/map', 'map'),
                    ('/map_metadata', 'map_metadata'),
                    ('/diagnostics', 'diagnostics'),
                ],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_slam',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'autostart': True,
                        'node_names': ['slam_toolbox'],
                        'bond_timeout': 0.0,
                    }
                ],
                remappings=[('/diagnostics', 'diagnostics')],
            ),
        ]

        # map_saver_node exposes /save_map (std_srvs/srv/SetBool).
        actions.append(
            Node(
                package='lekiwi_navigation',
                executable='map_saver_node',
                name='map_saver_node',
                output='screen',
                parameters=[
                    f'{pkg_nav}/config/nav2/map_saver.yaml',
                    {'use_sim_time': use_sim_time},
                    {'map_frame': f'{prefix}map', 'base_frame': f'{prefix}base_footprint'},
                ],
                remappings=public_service_events(),
            )
        )

        return actions + [monitor]

    else:  # amcl
        # ── map_server + AMCL ──────────────────────────────────────────────
        amcl_extra_params = {'use_sim_time': use_sim_time}
        amcl_extra_params.update(
            {
                'base_frame_id': f'{prefix}base_footprint',
                'odom_frame_id': f'{prefix}odom',
                'global_frame_id': f'{prefix}map',
            }
        )
        if start_pose:
            amcl_extra_params.update(
                {
                    'set_initial_pose': True,
                    'initial_pose.x': start_pose[0],
                    'initial_pose.y': start_pose[1],
                    'initial_pose.yaw': start_pose[2],
                }
            )
        else:
            import logging

            logging.getLogger('launch').warning(
                f"[slam.launch.py] No starting_pose.yaml found for map '{map_name}'. "
                'AMCL will not publish map->odom until you set an initial pose '
                "(e.g. via Foxglove's Publish Pose tool on the /initialpose topic)."
            )

        return [
            monitor,
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'yaml_filename': map_file,
                    }
                ],
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[
                    f'{pkg_nav}/config/nav2/amcl.yaml',
                    amcl_extra_params,
                ],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                remappings=[('/diagnostics', 'diagnostics')],
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'autostart': True,
                        'node_names': ['map_server', 'amcl'],
                    }
                ],
            ),
        ]


def generate_launch_description():
    """Declare mission/map_name/use_sim_time and launch via launch_setup."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'frame_prefix',
                default_value='',
                description='TF frame prefix, e.g. robot1/; set by lekiwi.launch.py.',
            ),
            DeclareLaunchArgument(
                'mission',
                default_value='',
                description=(
                    'Navigation mission (auto-detected from map_name if not set): '
                    'not set + no map_name = slam_toolbox mapping; '
                    'not set + map_name = amcl; '
                    'map = slam_toolbox mapping; '
                    'slam = slam_toolbox localization (requires map_name); '
                    'amcl = AMCL on static map (requires map_name).'
                ),
            ),
            DeclareLaunchArgument(
                'map_name',
                default_value='',
                description=(
                    'Subdirectory name of the map to load for amcl or slam_toolbox localization '
                    '(e.g. livingroom1). The full path is constructed automatically.'
                ),
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use /clock from a sim instead of system time.',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
