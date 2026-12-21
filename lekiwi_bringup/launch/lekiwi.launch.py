#!/usr/bin/env python3
"""Launch the LeKiwi base and the assemblies selected in hardware.yaml."""

import importlib.util
import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare
from lekiwi_control.service_events import public_service_event
from lekiwi_mujoco.hardware_config import load_hardware_config
import yaml


def _load_launch_file(path):
    """Import another launch file, to run its argument checks before anything starts."""
    spec = importlib.util.spec_from_file_location(os.path.basename(path).replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_setup(context):
    """Build the robot's actions, placed under the robot namespace when one is set."""
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    if not re.fullmatch(r'([A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*)?', namespace):
        raise RuntimeError(
            f"[lekiwi.launch.py] Launch argument 'namespace' must be a valid ROS name "
            f'such as robot1, got {namespace!r}.'
        )
    # The TF frame prefix is 'robot1/' for namespace robot1 and '' for none; included launch
    # files read it.
    frame_prefix = os.path.join(namespace, '')
    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                SetLaunchConfiguration('frame_prefix', frame_prefix),
                *_launch_actions(context, frame_prefix),
            ]
        )
    ]


def _launch_actions(context, prefix):
    """Validate arguments and include control, navigation and the configured base sensors."""
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    hardware = load_hardware_config(hardware_config)
    enable_camera = IfCondition(LaunchConfiguration('enable_camera')).evaluate(context)
    diagnostics = IfCondition(LaunchConfiguration('diagnostics')).evaluate(context)
    use_mock = LaunchConfiguration('use_mock').perform(context)
    fusion_mode = LaunchConfiguration('fusion_mode').perform(context)
    map_name = LaunchConfiguration('map_name').perform(context)
    pointcloud = IfCondition(LaunchConfiguration('pointcloud')).evaluate(context)
    depth_costmap = IfCondition(LaunchConfiguration('depth_costmap')).evaluate(context)
    ceiling_costmap = IfCondition(LaunchConfiguration('ceiling_costmap')).evaluate(context)
    mission = LaunchConfiguration('mission').perform(context)
    wp_loops = LaunchConfiguration('wp_loops').perform(context)
    use_composition = LaunchConfiguration('use_composition').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
    mujoco_gui = LaunchConfiguration('mujoco_gui').perform(context)
    joy = LaunchConfiguration('joy').perform(context)
    sts_serial_port = LaunchConfiguration('sts_serial_port').perform(context)
    mujoco_model = LaunchConfiguration('mujoco_model').perform(context)
    mujoco_scene = LaunchConfiguration('mujoco_scene').perform(context)

    tof, audio = (hardware[name] for name in ('vl53l5cx', 'respeaker'))
    enable_camera = enable_camera and hardware['gemini2']

    if not hardware['imu'] and fusion_mode in ('base', 'imu'):
        raise RuntimeError(
            f'[lekiwi.launch.py] imu: false in the hardware file requires fusion_mode:=odom '
            f'(fusion_mode:={fusion_mode!r} needs the BNO055).'
        )

    # Checked here, before any process starts: the included files only reach these checks
    # after control's nodes are running, and failing then can leave them behind.
    if not wp_loops.strip().isdigit():
        raise RuntimeError(
            f"[lekiwi.launch.py] Launch argument 'wp_loops' must be a non-negative integer, "
            f'got {wp_loops!r}.'
        )
    IfCondition(LaunchConfiguration('use_composition')).evaluate(context)

    if sim:
        # Running in MuJoCo implies sim time and mock hardware - forced here defensively
        # rather than relying solely on control.launch.py's mujoco branch never opening the
        # real port.
        use_sim_time = 'true'
        use_mock = use_mock or 'true'

    pkg_control = FindPackageShare('lekiwi_control').perform(context)
    pkg_nav = FindPackageShare('lekiwi_navigation').perform(context)

    nav_launch = os.path.join(get_package_share_directory('lekiwi_navigation'), 'launch')
    _load_launch_file(os.path.join(nav_launch, 'ekf.launch.py')).ekf_config(fusion_mode)
    if hardware['lidar']:
        _load_launch_file(os.path.join(nav_launch, 'slam.launch.py')).check_mission(
            mission, map_name
        )

    def include(pkg, path, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource([f'{pkg}/{path}']),
            launch_arguments=(args or {}).items(),
        )

    control_args = {
        'enable_camera': str(enable_camera).lower(),
        'pointcloud': str(pointcloud).lower(),
        'diagnostics': str(diagnostics).lower(),
        'use_mock': use_mock,
        'use_sim_time': use_sim_time,
        'joy': joy,
        'sts_serial_port': sts_serial_port,
        'mujoco_model': mujoco_model,
        'enable_odom_tf': 'false',  # the navigation EKF publishes odom -> base_footprint
    }
    control_args['hardware_config'] = hardware_config
    if sim:
        control_args['ros2_control_hardware_type'] = 'mujoco'
        control_args['mujoco_headless'] = (
            'false' if mujoco_gui.lower() in ('true', '1') else 'true'
        )
        control_args['mujoco_scene'] = mujoco_scene
    control = include(pkg_control, 'launch/control.launch.py', control_args)

    # Display-only maps: Nav2 plans on LiDAR and the EKF alone. Each needs the sensor that
    # feeds it.
    sensor_costmaps = [
        name
        for name, wanted in (
            ('depth_costmap', depth_costmap and pointcloud and enable_camera),
            ('ceiling_costmap', ceiling_costmap and hardware['vl53l5cx']),
        )
        if wanted
    ]

    if hardware['lidar']:
        nav = include(
            pkg_nav,
            'launch/navigation.launch.py',
            {
                'fusion_mode': fusion_mode,
                'mission': mission,
                'map_name': map_name,
                'use_sim_time': use_sim_time,
                'diagnostics': str(diagnostics).lower(),
                'wp_loops': wp_loops,
                'use_composition': use_composition,
                'costmaps': ','.join(sensor_costmaps),
                'frame_prefix': prefix,
            },
        )
    else:
        # SLAM, Nav2 and the collision monitor need /scan; only the odometry EKF runs.
        nav = include(
            pkg_nav,
            'launch/ekf.launch.py',
            {
                'fusion_mode': fusion_mode,
                'use_sim_time': use_sim_time,
            },
        )

    actions = [control, nav]

    if diagnostics:
        pkg_bringup = FindPackageShare('lekiwi_bringup').perform(context)
        analyzer_file = f'{pkg_bringup}/config/diagnostic_aggregator.yaml'
        enabled_analyzers = {
            'motors': not sim,
            'imu': hardware['imu'] and not sim,
            'battery': hardware['battery_monitor'] and not sim,
            'patrol': hardware['lidar'],
        }
        if any(enabled_analyzers.values()):
            if not all(enabled_analyzers.values()):
                with open(analyzer_file) as stream:
                    analyzer_config = yaml.safe_load(stream)
                sections = analyzer_config['/**/analyzers']['ros__parameters']
                for name, enabled in enabled_analyzers.items():
                    if not enabled:
                        sections.pop(name, None)
                with tempfile.NamedTemporaryFile(
                    mode='w', suffix='.yaml', prefix='lekiwi_diagnostics_', delete=False
                ) as stream:
                    yaml.safe_dump(analyzer_config, stream)
                    analyzer_file = stream.name
            # The aggregator hardcodes absolute /diagnostics* names; relative is the same topic
            # at the root.
            remappings = [
                (f'/{name}', name)
                for name in ('diagnostics', 'diagnostics_agg', 'diagnostics_toplevel_state')
            ]
            actions.append(
                Node(
                    package='diagnostic_aggregator',
                    executable='aggregator_node',
                    name='analyzers',
                    output='log',
                    parameters=[
                        analyzer_file,
                        {'use_sim_time': use_sim_time.lower() in ('true', '1')},
                    ],
                    remappings=remappings,
                )
            )

    if sim:
        # laser/audio/battery_monitor/real camera have no simulated equivalent, or are
        # already hosted directly by control.launch.py's mujoco control node instead.
        return actions

    pkg_bringup = FindPackageShare('lekiwi_bringup').perform(context)

    if hardware['lidar']:
        actions.append(include(pkg_bringup, 'launch/laser.launch.py'))

    if tof:
        # Its start-up stalls the shared I2C bus, so wait until the controllers are active.
        actions.append(
            TimerAction(period=20.0, actions=[include(pkg_bringup, 'launch/tof.launch.py')])
        )

    if audio:
        pkg_audio = FindPackageShare('lekiwi_audio').perform(context)
        actions.append(include(pkg_audio, 'launch/audio.launch.py'))

    # Starts both battery_monitor_node and battery_events_node (the latter exposes
    # /battery_low, /battery_critical, /battery_full, /charger_connected as SetBool
    # services for indicator_node). battery_params_file is left at its own default
    # (ina260_battery_monitor's own config/battery.yaml) deliberately - only the one
    # LeKiwi-specific override goes here, layered on top via battery_overrides_file, so
    # this never re-duplicates (and re-drifts from) the upstream package's own defaults.
    # Argument names are battery-prefixed, not the generic params_file/overrides_file -
    # nav2.launch.py (included above, as `nav`) declares its own params_file argument in
    # this same launch tree's shared LaunchConfiguration namespace, and a generic name
    # here would silently resolve to nav2's value instead of this package's own default
    # (found the hard way - see battery_monitor.launch.py's own module docstring).
    if hardware['battery_monitor']:
        pkg_ina260 = FindPackageShare('ina260_battery_monitor').perform(context)
        # The included nodes are not ours to edit: remap their services' hidden events for the
        # include's scope only (SetRemap is scoped by the group).
        battery_overrides = f'{pkg_bringup}/config/battery_overrides.yaml'
        battery = include(
            pkg_ina260,
            'launch/battery_monitor.launch.py',
            {'battery_overrides_file': battery_overrides},
        )
        remaps = [
            SetRemap(*public_service_event(service))
            for service in ('battery_low', 'battery_critical', 'battery_full', 'charger_connected')
        ]
        actions.append(GroupAction([*remaps, battery]))

    # Start the fitted Gemini 2 via the local driver launch.
    if hardware['gemini2']:
        camera = include(
            pkg_bringup,
            'launch/gemini2.launch.py',
            {
                'enable_camera': str(enable_camera).lower(),
                'pointcloud': str(pointcloud).lower(),
            },
        )
        actions.append(camera)

    return actions


def generate_launch_description():
    """Declare all top-level LeKiwi launch arguments and launch via launch_setup."""
    declared_arguments = [
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Robot namespace (e.g. robot1): every node, topic, service and action '
            'moves under /<namespace>/ and TF frames get a <namespace>/ prefix. '
            "Empty (default) keeps today's unnamespaced names.",
        ),
        DeclareLaunchArgument(
            'hardware_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('lekiwi_bringup'), 'config', 'hardware.yaml']
            ),
            description='Optional robot assemblies.',
        ),
        DeclareLaunchArgument(
            'enable_camera',
            default_value='true',
            description='Start the selected real or simulated camera; false retains geometry.',
        ),
        DeclareLaunchArgument(
            'diagnostics',
            default_value='false',
            description=(
                'Single flag for every /diagnostics publisher and consumer: launches motor '
                'and IMU diagnostics nodes in lekiwi_control, enables patrol status publishing '
                'in waypoint_recorder_node (lekiwi_navigation), and launches a '
                'diagnostic_aggregator node (see '
                'lekiwi_bringup/config/diagnostic_aggregator.yaml) '
                'that rolls all three up into one top-level status on /diagnostics_agg. '
                'false disables publishing from all of them, not just the aggregator.'
            ),
        ),
        DeclareLaunchArgument(
            'use_mock',
            default_value='',
            description='[advanced/debug] Mock mode override (true/false); empty means use '
            'urdf_config.yaml value.',
        ),
        DeclareLaunchArgument(
            'joy',
            default_value='false',
            description='Launch joy_node on this device. Set true when the joystick is '
            'connected locally; '
            'leave false when /joy is published from a remote device.',
        ),
        DeclareLaunchArgument(
            'sts_serial_port',
            default_value='',
            description='[advanced/debug] Serial port override; empty string means use '
            'urdf_config.yaml value.',
        ),
        DeclareLaunchArgument(
            'mujoco_model',
            default_value='',
            description='[advanced, sim only] Path to a pre-built MJCF file to load; empty means '
            'xacro-process it at launch time instead (base model).',
        ),
        DeclareLaunchArgument(
            'fusion_mode',
            default_value='base',
            description=(
                '[advanced] EKF sensor fusion mode: '
                'base = wheel odom + BNO055 (default); '
                'imu = BNO055 only (test platform); '
                'odom = wheel odom only (debug).'
            ),
        ),
        DeclareLaunchArgument(
            'pointcloud',
            default_value='false',
            description='Publish the Gemini 2 colored point cloud; the real camera also '
            'publishes the Cloudini-compressed cloud.',
        ),
        DeclareLaunchArgument(
            'depth_costmap',
            default_value='false',
            description=(
                'Build a 3D octomap (/depth_costmap/...) from the depth camera '
                'point cloud, for display and other '
                'uses. Nav2 does not use it. Starts only when depth_costmap:=true '
                'and pointcloud:=true with the camera.'
            ),
        ),
        DeclareLaunchArgument(
            'ceiling_costmap',
            default_value='false',
            description=(
                'Build a 3D octomap (/ceiling_costmap/...) from the ToF imager, '
                'for display and other '
                'uses. Nav2 does not use it. Starts only when '
                'ceiling_costmap:=true and the ToF imager is enabled (vl53l5cx: '
                'true).'
            ),
        ),
        DeclareLaunchArgument(
            'mission',
            default_value='',
            description=(
                'Navigation mission: empty preserves current default behavior '
                '(no map_name = map, map_name set = amcl); '
                'map = slam_toolbox mapping; '
                'slam = slam_toolbox localization on an existing map; '
                'amcl = AMCL on a static map.'
            ),
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description=(
                'Subdirectory name of the map to load for slam or amcl missions '
                '(e.g. livingroom1). Required for slam and amcl.'
            ),
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='false',
            description='Load the Nav2 nodes into one container instead of one process each '
            '(same names, parameters and remappings).',
        ),
        DeclareLaunchArgument(
            'wp_loops',
            default_value='0',
            description=(
                "Overrides lekiwi_navigation/config/nav2/waypoint_recorder.yaml's "
                'number_of_loops (total patrol passes per start): 0 = loop forever (default), '
                'N>0 = exactly N passes.'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator instead of system time (forwarded to '
            'control & navigation).',
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Run against MuJoCo instead of real hardware: forces use_sim_time and '
            'use_mock, and skips laser/tof/audio/battery_monitor/real camera (laser is hosted '
            'by the mujoco control node itself; the other three have no simulated '
            'equivalent at all). The base model is generated from the hardware profile.',
        ),
        DeclareLaunchArgument(
            'mujoco_scene',
            default_value='flat',
            description='[sim only] World for the simulated robot: flat, arena, home '
            '(apartment with pushable '
            'obstacles), maze, none, or a scene MJCF path. Ignored unless sim:=true.',
        ),
        DeclareLaunchArgument(
            'mujoco_gui',
            default_value='false',
            description='[sim only] Launch with the MuJoCo Simulate viewer attached.',
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
