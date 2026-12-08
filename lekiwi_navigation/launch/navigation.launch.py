#!/usr/bin/env python3
"""
Launch the LeKiwi navigation stack.

Main entry point for the lekiwi_navigation package.

Declares shared navigation arguments and forwards them to ekf.launch.py,
slam.launch.py, and nav2.launch.py.

    ekf.launch.py   — robot_localization EKF (wheel odom + IMU → /odometry/filtered)
    slam.launch.py  — slam_toolbox (mapping or localization) or AMCL + map_server
    nav2.launch.py  — Nav2 nodes (controller, planner, behavior, bt_navigator,
                       velocity_smoother, collision_monitor)

Launch arguments:
    fusion_mode  base | imu | odom  (default: base)
    mission      map | slam | amcl  (default: auto-detected from map_name;
                   see slam.launch.py for full semantics)
    map_name     subdirectory under maps/
    use_sim_time true | false  (default: false)
    diagnostics  true | false  (default: false) - forwarded to nav2.launch.py for
                   waypoint_recorder_node's patrol status publishing
    wp_loops     non-negative int (default: 0 = loop forever) - forwarded to nav2.launch.py,
                   overrides waypoint_recorder.yaml's number_of_loops
    costmaps     comma-separated display-only 3D maps to start: depth_costmap, ceiling_costmap
    (default: none)
    frame_prefix TF frame prefix of the display-only maps, e.g. robot1/ (default: '')

The display-only maps are octomap_servers (/depth_costmap, /ceiling_costmap) that build 3D
occupancy from a point cloud.
Nav2's planner, controller and collision monitor do not read them: they stay on the LiDAR and
the EKF.
"""

import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
import yaml

# the point cloud each display-only map is built from, relative to the robot's namespace
_CLOUDS = {'depth_costmap': 'gemini2/depth_registered/points', 'ceiling_costmap': 'tof/pointcloud'}


def frame_overrides(names, prefix):
    """
    Create independent frame-parameter dictionaries for each map.

    Per-map frame parameters; each gets its own dict, because ROS's parameter parser rejects
    YAML aliases.
    """
    return {
        f'/**/{n}/octomap_server': {
            'ros__parameters': {
                'frame_id': f'{prefix}odom',
                'base_frame_id': f'{prefix}base_footprint',
            }
        }
        for n in names
    }


def sensor_maps(context):
    """One octomap_server per requested display-only map."""
    names = [
        n.strip() for n in LaunchConfiguration('costmaps').perform(context).split(',') if n.strip()
    ]
    unknown = [n for n in names if n not in _CLOUDS]
    if unknown:
        raise RuntimeError(
            f'[navigation.launch.py] unknown costmaps {unknown}; choose from {list(_CLOUDS)}'
        )
    prefix = LaunchConfiguration('frame_prefix').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in (
        'true',
        '1',
    )
    params = ParameterFile(
        PathJoinSubstitution(
            [FindPackageShare('lekiwi_navigation'), 'config', 'nav2', 'sensor_octomaps.yaml']
        )
    )
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as handle:
        yaml.dump(frame_overrides(names, prefix), handle)
    # the robot's namespace is `prefix` without its trailing slash; topics are absolute so the
    # map's own namespace is not in them
    cloud = lambda n: f'/{prefix}{_CLOUDS[n]}'  # noqa: E731
    return [
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            namespace=n,
            output='log',
            parameters=[params, ParameterFile(handle.name), {'use_sim_time': use_sim_time}],
            remappings=[('cloud_in', cloud(n))],
        )
        for n in names
    ]


def generate_launch_description():
    """Declare navigation arguments and include ekf/slam/nav2 launch files."""
    pkg_nav = FindPackageShare('lekiwi_navigation')

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution([pkg_nav, 'launch', 'ekf.launch.py']),
            ]
        ),
        launch_arguments={
            'fusion_mode': LaunchConfiguration('fusion_mode'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution([pkg_nav, 'launch', 'slam.launch.py']),
            ]
        ),
        launch_arguments={
            'mission': LaunchConfiguration('mission'),
            'map_name': LaunchConfiguration('map_name'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution([pkg_nav, 'launch', 'nav2.launch.py']),
            ]
        ),
        launch_arguments={
            'map_name': LaunchConfiguration('map_name'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'diagnostics': LaunchConfiguration('diagnostics'),
            'wp_loops': LaunchConfiguration('wp_loops'),
            'use_composition': LaunchConfiguration('use_composition'),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'fusion_mode',
                default_value='base',
                description=(
                    'EKF sensor fusion mode: '
                    'base = wheel odom + BNO055 (ekf.yaml); '
                    'imu = BNO055 only (ekf_imu.yaml); '
                    'odom = wheel odom only (ekf_odom.yaml).'
                ),
            ),
            DeclareLaunchArgument(
                'mission',
                default_value='',
                description=(
                    'Navigation mission selector. For exact mode behavior, '
                    'map requirements, and validation rules see slam.launch.py.'
                ),
            ),
            DeclareLaunchArgument(
                'map_name',
                default_value='',
                description=(
                    'Subdirectory name under lekiwi_navigation/maps/ to load '
                    '(e.g. livingroom). Also tells '
                    "nav2.launch.py where to load this map's keepout/speed filter masks "
                    'from (its filters/ subfolder) - empty disables both filters.'
                ),
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use /clock from a simulator instead of system time.',
            ),
            DeclareLaunchArgument(
                'diagnostics',
                default_value='false',
                description=(
                    'Forwarded to nav2.launch.py: publish waypoint_recorder_node patrol status '
                    'to /diagnostics. Same flag lekiwi_control uses for motor/IMU diagnostics.'
                ),
            ),
            DeclareLaunchArgument(
                'wp_loops',
                default_value='0',
                description=(
                    "Forwarded to nav2.launch.py: overrides waypoint_recorder.yaml's "
                    'number_of_loops. 0 = loop forever (default), N>0 = exactly N passes.'
                ),
            ),
            DeclareLaunchArgument(
                'use_composition',
                default_value='false',
                description='Forwarded to nav2.launch.py: load the Nav2 nodes into one container.',
            ),
            DeclareLaunchArgument(
                'costmaps',
                default_value='',
                description='Comma-separated display-only maps: depth_costmap, ceiling_costmap.',
            ),
            DeclareLaunchArgument(
                'frame_prefix',
                default_value='',
                description='TF frame prefix of the display-only maps, e.g. robot1/.',
            ),
            ekf,
            slam,
            nav2,
            OpaqueFunction(function=sensor_maps),
        ]
    )
