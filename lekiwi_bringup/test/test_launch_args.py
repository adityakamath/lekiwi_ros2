#!/usr/bin/env python3
"""
Smoke tests for lekiwi_bringup launch argument surfaces.

CLI smoke checks cover argument declarations; validation and hardware routing
are inspected directly through launch setup functions.

These tests do NOT start any nodes - they only validate the launch surface.
"""

import subprocess

from launch.conditions import InvalidConditionExpressionError
import pytest


def _show_arguments(package, launch_file, extra_args=None):
    """Run `ros2 launch --show-arguments` and return stdout + returncode."""
    cmd = ['ros2', 'launch', '--show-arguments', package, launch_file]
    if extra_args:
        cmd += extra_args
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    return result.stdout + result.stderr, result.returncode


def _unwrapped(actions):
    """
    Return robot actions without the enclosing namespace group.

    The robot's actions without the namespace group lekiwi.launch.py wraps them in.
    """
    from launch.actions import GroupAction

    if len(actions) != 1 or not isinstance(actions[0], GroupAction):
        return actions
    flat = []
    for a in actions[0].get_sub_entities():
        # A nested group (the battery include with its service-event remaps) is flattened too.
        flat.extend(a.get_sub_entities() if isinstance(a, GroupAction) else [a])
    return [
        a
        for a in flat
        # Also drops SetLaunchConfiguration and SetRemap.
        if not type(a).__name__.startswith(('Push', 'Pop', 'Set'))
    ]


def _validate_setup(package, filename, overrides):
    """Call validation directly; ros2 launch --noninteractive is not a dry-run."""
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    path = Path(__file__).resolve().parents[2] / package / 'launch' / filename
    spec = importlib.util.spec_from_file_location(package + filename, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(overrides)
    return _unwrapped(module.launch_setup(context))


# ── lekiwi.launch.py argument surface ────────────────────────────────────────


class TestLekiwiBringupArgs:
    """Checks that the top-level launch declares all expected arguments."""

    EXPECTED_ARGS = [
        'enable_camera',
        'diagnostics',
        'use_mock',
        'joy',
        'sts_serial_port',
        'mujoco_model',
        'fusion_mode',
        'hardware_config',
        'pointcloud',
        'depth_costmap',
        'mission',
        'map_name',
        'wp_loops',
        'use_sim_time',
    ]

    def test_expected_args_declared(self):
        output, _ = _show_arguments('lekiwi_bringup', 'lekiwi.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not found in lekiwi.launch.py"


# ── slam.launch.py argument surface ──────────────────────────────────────────


class TestSlamLaunchArgs:
    """Checks that slam.launch.py declares all expected arguments."""

    EXPECTED_ARGS = ['mission', 'map_name', 'use_sim_time']

    def test_expected_args_declared(self):
        output, _ = _show_arguments('lekiwi_navigation', 'slam.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not found in slam.launch.py"


@pytest.mark.parametrize(
    'package,filename,overrides,error',
    [
        ('lekiwi_bringup', 'lekiwi.launch.py', {'diagnostics': 'yes'}, 'diagnostics'),
        ('lekiwi_navigation', 'slam.launch.py', {'mission': 'invalid'}, 'mission'),
        ('lekiwi_navigation', 'slam.launch.py', {'mission': 'slam'}, 'map_name'),
        ('lekiwi_navigation', 'slam.launch.py', {'mission': 'amcl'}, 'map_name'),
        ('lekiwi_navigation', 'slam.launch.py', {'use_sim_time': 'notabool'}, 'use_sim_time'),
        ('lekiwi_navigation', 'nav2.launch.py', {'log_level': 'verbose'}, 'log_level'),
        ('lekiwi_navigation', 'nav2.launch.py', {'diagnostics': 'yes'}, 'diagnostics'),
        ('lekiwi_navigation', 'nav2.launch.py', {'autostart': 'yes'}, 'autostart'),
    ],
)
def test_invalid_launch_values_are_rejected(package, filename, overrides, error):
    if error in {'diagnostics', 'use_sim_time', 'autostart'}:
        with pytest.raises(InvalidConditionExpressionError, match='invalid condition expression'):
            _validate_setup(package, filename, overrides)
    else:
        with pytest.raises(RuntimeError, match=error):
            _validate_setup(package, filename, overrides)


# ── laser.launch.py argument surface ─────────────────────────────────────────


class TestLaserLaunchArgs:
    """Checks that laser.launch.py declares all expected arguments."""

    def test_expected_args_declared(self):
        output, _ = _show_arguments('lekiwi_bringup', 'laser.launch.py')
        for arg in ('custom_filter',):
            assert arg in output, f"Expected argument '{arg}' not found in laser.launch.py"


@pytest.mark.parametrize('enabled,sim', [('true', 'false'), ('false', 'false'), ('true', 'true')])
def test_camera_enable_is_forwarded_and_driver_is_lazy(enabled, sim, monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch_ros.substitutions import FindPackageShare

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('lekiwi_camera_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['enable_camera'] == 'true'
    context.launch_configurations.update(enable_camera=enabled, sim=sim, diagnostics='false')
    lookups = []

    def find(self, package):
        lookups.append(package)
        assert package != 'depthai_ros_driver'
        return '/unused/' + package

    monkeypatch.setattr(FindPackageShare, 'find', find)
    monkeypatch.setattr(
        module,
        'load_hardware_config',
        lambda path: {
            'vl53l5cx': False,
            'respeaker': False,
            'gemini2': True,
            'shelf': True,
            'lidar': True,
            'imu': True,
            'battery_monitor': True,
        },
    )
    actions = _unwrapped(module.launch_setup(context))
    control_args = dict(actions[0].launch_arguments)
    assert control_args['enable_camera'] == enabled
    assert control_args['pointcloud'] == 'false'
    streaming = sim == 'false'
    assert ('lekiwi_bringup' in lookups) == streaming
    assert len(actions) == (5 if streaming else 2)
    if streaming:
        assert dict(actions[-1].launch_arguments)['enable_camera'] == enabled
        source = actions[-1].launch_description_source
        monkeypatch.setattr(source, '_get_launch_description', lambda path: LaunchDescription())
        source.get_launch_description(context)
        assert source.location.endswith('gemini2.launch.py')


def test_base_uses_its_own_camera_launch(monkeypatch):
    """
    Check the recommended base and static Gemini 2 configuration.

    The recommended base + static Gemini 2 starts lekiwi_bringup's driver launch and uses
    the local camera wrapper.
    """
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch_ros.substitutions import FindPackageShare

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('lekiwi_base_camera_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(sim='false', diagnostics='false')
    lookups = []

    def find(self, package):
        lookups.append(package)
        return '/unused/' + package

    monkeypatch.setattr(FindPackageShare, 'find', find)
    monkeypatch.setattr(
        module,
        'load_hardware_config',
        lambda path: {
            'vl53l5cx': False,
            'respeaker': False,
            'gemini2': True,
            'shelf': True,
            'lidar': True,
            'imu': True,
            'battery_monitor': True,
        },
    )
    actions = _unwrapped(module.launch_setup(context))
    source = actions[-1].launch_description_source
    monkeypatch.setattr(source, '_get_launch_description', lambda path: LaunchDescription())
    source.get_launch_description(context)
    assert source.location == '/unused/lekiwi_bringup/launch/gemini2.launch.py'


def test_gemini2_cloudini_compressor_only_with_pointcloud(monkeypatch):
    """
    Check that compression follows the colored point-cloud option.

    The Cloudini compressor container starts only when the colored point cloud is
    enabled.
    """
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.substitutions import FindPackageShare

    path = Path(__file__).resolve().parents[1] / 'launch/gemini2.launch.py'
    spec = importlib.util.spec_from_file_location('lekiwi_gemini2_pointcloud_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        FindPackageShare,
        'find',
        lambda self, package: str(Path(__file__).resolve().parents[1])
        if package == 'lekiwi_bringup'
        else '/unused/' + package,
    )

    def setup(pointcloud):
        context = LaunchContext()
        context.launch_configurations.update(
            enable_camera='true',
            pointcloud=pointcloud,
            frame_prefix='',
            pointcloud_decimation='2',
            serial_number='',
            usb_port='',
        )
        return _unwrapped(module.launch_setup(context))

    def containers(pointcloud):
        return [a for a in setup(pointcloud) if isinstance(a, ComposableNodeContainer)]

    assert containers('false') == []
    assert len(containers('true')) == 1
    # The decimation parameter must be set before the driver include to take effect
    actions = setup('true')
    names = [type(a).__name__ for a in actions]
    assert names.index('SetParameter') < names.index('IncludeLaunchDescription')


@pytest.mark.parametrize(
    'disabled,absent_includes,retained_includes',
    [
        ('vl53l5cx', {'tof.launch.py'}, {'laser.launch.py', 'audio.launch.py'}),
        ('respeaker', {'audio.launch.py'}, {'laser.launch.py', 'tof.launch.py'}),
        ('gemini2', {'gemini2.launch.py'}, {'laser.launch.py', 'tof.launch.py'}),
        ('shelf', set(), {'laser.launch.py', 'tof.launch.py', 'audio.launch.py'}),
        (
            'battery_monitor',
            {'battery_monitor.launch.py'},
            {'laser.launch.py', 'tof.launch.py', 'audio.launch.py'},
        ),
        (
            'lidar',
            {'laser.launch.py'},
            {'tof.launch.py', 'audio.launch.py', 'battery_monitor.launch.py'},
        ),
    ],
)
def test_hardware_config_controls_independent_driver_includes(
    disabled, absent_includes, retained_includes, tmp_path, monkeypatch
):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch_ros.substitutions import FindPackageShare
    import yaml

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('lekiwi_components_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump({disabled: False}))
    context.launch_configurations['hardware_config'] = str(config)
    monkeypatch.setattr(FindPackageShare, 'find', lambda self, package: '/unused/' + package)
    actions = _unwrapped(module.launch_setup(context))
    args = dict(actions[0].launch_arguments)
    assert args['hardware_config'] == str(config)
    assert (
        not {'lidar', 'laser', 'tof', 'audio', 'respeaker', 'speaker', 'gemini2', 'shelf'}
        & args.keys()
    )
    includes = set()
    from launch.actions import TimerAction

    flat = [
        a
        for action in actions
        for a in (action.actions if isinstance(action, TimerAction) else [action])
    ]
    for action in flat:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            monkeypatch.setattr(
                source, '_get_launch_description', lambda path: LaunchDescription()
            )
            source.get_launch_description(context)
            includes.add(Path(source.location).name)
    assert not absent_includes & includes
    assert retained_includes <= includes


def test_robot_composition_and_fusion_come_only_from_hardware_file(tmp_path, monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument
    from launch_ros.substitutions import FindPackageShare
    import yaml

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('hardware_composition_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    declared = []
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            declared.append(action.name)
            action.execute(context)
    assert not {
        'imu',
        'battery_monitor',
        'respeaker',
        'lidar',
        'vl53l5cx',
        'gemini2',
        'shelf',
        'rpi5',
        'speaker',
        'tray',
        'payload',
    } & set(declared)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump({'respeaker': False, 'vl53l5cx': False}))
    context.launch_configurations['hardware_config'] = str(config)
    monkeypatch.setattr(FindPackageShare, 'find', lambda self, package: '/unused/' + package)
    actions = _unwrapped(module.launch_setup(context))
    assert dict(actions[0].launch_arguments)['hardware_config'] == str(config)
    assert dict(actions[1].launch_arguments)['fusion_mode'] == 'base'
    assert len(actions) == 5  # Control, navigation, default LiDAR/battery, selected camera.
    source = actions[-1].launch_description_source
    monkeypatch.setattr(source, '_get_launch_description', lambda path: LaunchDescription())
    source.get_launch_description(context)
    assert 'gemini2.launch.py' in source.location


def test_disabled_lidar_runs_only_the_ekf_and_skips_the_driver(tmp_path, monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch_ros.substitutions import FindPackageShare
    import yaml

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('lidar_off_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump({'lidar': False}))
    context.launch_configurations.update(hardware_config=str(config))
    monkeypatch.setattr(FindPackageShare, 'find', lambda self, package: '/unused/' + package)
    includes = {}
    for action in _unwrapped(module.launch_setup(context)):
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            monkeypatch.setattr(
                source, '_get_launch_description', lambda path: LaunchDescription()
            )
            source.get_launch_description(context)
            includes[Path(source.location).name] = dict(action.launch_arguments)
    assert {'ekf.launch.py', 'control.launch.py'} <= includes.keys()
    assert not {'navigation.launch.py', 'laser.launch.py'} & includes.keys()
    assert includes['ekf.launch.py']['fusion_mode'] == 'base'


@pytest.mark.parametrize('fusion_mode,allowed', [('base', False), ('imu', False), ('odom', True)])
def test_disabled_imu_requires_wheel_odometry_fusion(fusion_mode, allowed, tmp_path, monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.substitutions import FindPackageShare
    import yaml

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('imu_fusion_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump({'imu': False}))
    context.launch_configurations.update(hardware_config=str(config), fusion_mode=fusion_mode)
    monkeypatch.setattr(FindPackageShare, 'find', lambda self, package: '/unused/' + package)
    if allowed:
        actions = _unwrapped(module.launch_setup(context))
        assert dict(actions[1].launch_arguments)['fusion_mode'] == 'odom'
    else:
        with pytest.raises(RuntimeError, match='fusion_mode:=odom'):
            _unwrapped(module.launch_setup(context))


@pytest.mark.parametrize('sim', [True, False])
def test_navigation_and_default_sensors_launch(sim, tmp_path, monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch_ros.substitutions import FindPackageShare
    import yaml

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('sensor_fallback_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump({'respeaker': False, 'vl53l5cx': False, 'gemini2': False}))
    # A debug override must not request a sensor that is not fitted.
    context.launch_configurations.update(
        hardware_config=str(config), sim=str(sim).lower(), fusion_mode='imu'
    )
    lookups = []

    def find(self, package):
        lookups.append(package)
        return '/unused/' + package

    monkeypatch.setattr(FindPackageShare, 'find', find)
    actions = _unwrapped(module.launch_setup(context))
    includes = {}
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            monkeypatch.setattr(
                source, '_get_launch_description', lambda path: LaunchDescription()
            )
            source.get_launch_description(context)
            includes[Path(source.location).name] = dict(action.launch_arguments)
    nav_name = 'navigation.launch.py'
    assert nav_name in includes
    assert 'navigation.launch.py' in includes
    assert 'ekf.launch.py' not in includes
    expected_fusion = 'imu'
    assert includes[nav_name]['fusion_mode'] == expected_fusion
    assert includes['control.launch.py']['enable_odom_tf'] == 'false'
    assert ('laser.launch.py' in includes) == (not sim)
    assert ('battery_monitor.launch.py' in includes) == (not sim)
    assert ('ina260_battery_monitor' in lookups) == (not sim)


def test_camera_fps_is_not_a_launch_argument_and_real_rates_come_from_yaml(monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch_ros.substitutions import FindPackageShare

    root = Path(__file__).resolve().parents[2]
    for package, filename in [
        ('lekiwi_bringup', 'lekiwi.launch.py'),
        ('lekiwi_control', 'control.launch.py'),
        ('lekiwi_bringup', 'gemini2.launch.py'),
    ]:
        path = root / package / 'launch' / filename
        spec = importlib.util.spec_from_file_location(package + filename, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        declarations = [
            a
            for a in module.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument)
        ]
        assert 'camera_fps' not in {a.name for a in declarations}
    context = LaunchContext()
    for declaration in declarations:
        declaration.execute(context)
    monkeypatch.setattr(
        FindPackageShare,
        'find',
        lambda self, package: str(Path(__file__).resolve().parents[1])
        if package == 'lekiwi_bringup'
        else '/unused/' + package,
    )
    driver = next(
        a
        for a in _unwrapped(module.launch_setup(context))
        if isinstance(a, IncludeLaunchDescription)
    )
    args = dict(driver.launch_arguments)
    assert 'camera_fps' not in args
    assert args['color_fps'] == '10'
    assert args['depth_fps'] == '5'


def test_simulated_camera_rates_are_configured_in_yaml():
    from pathlib import Path

    import yaml

    config = Path(__file__).resolve().parents[2] / 'lekiwi_mujoco/config'
    for filename in ('mujoco_camera_plugin.yaml',):
        values = yaml.safe_load((config / filename).read_text())
        assert (
            values['/**']['ros__parameters']['mujoco_plugins']['mujoco_camera_plugin'][
                'camera_publish_rate'
            ]
            == 5.0
        )


@pytest.mark.parametrize(
    'settings,sim,expected',
    [
        ({}, False, {'motors', 'imu', 'battery', 'patrol'}),
        ({}, True, {'patrol'}),
        ({'imu': False}, False, {'motors', 'battery', 'patrol'}),
        ({'battery_monitor': False}, False, {'motors', 'imu', 'patrol'}),
        ({'lidar': False}, False, {'motors', 'imu', 'battery'}),
    ],
)
def test_diagnostic_analyzers_follow_enabled_sources(
    settings, sim, expected, tmp_path, monkeypatch
):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.substitutions import FindPackageShare
    import yaml

    monkeypatch.setattr(
        FindPackageShare,
        'find',
        lambda self, package: str(Path(__file__).resolve().parents[1])
        if package == 'lekiwi_bringup'
        else '/unused/' + package,
    )

    path = Path(__file__).resolve().parents[1] / 'launch/lekiwi.launch.py'
    spec = importlib.util.spec_from_file_location('diagnostic_source_audit', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump(settings))
    context.launch_configurations.update(
        hardware_config=str(config), diagnostics='true', sim=str(sim).lower()
    )
    if settings.get('imu') is False:
        context.launch_configurations['fusion_mode'] = 'odom'
    nodes = []
    original = module.Node

    def record(**kwargs):
        nodes.append(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, 'Node', record)
    _unwrapped(module.launch_setup(context))
    analyzers = [node for node in nodes if node.get('name') == 'analyzers']
    assert bool(analyzers) == bool(expected)
    if analyzers:
        params = yaml.safe_load(Path(analyzers[0]['parameters'][0]).read_text())['/**/analyzers'][
            'ros__parameters'
        ]
        assert set(params) - {'path'} == expected


def test_orbbec_component_receives_configured_camera_rates():
    """Resolve the installed upstream launch without starting a container or camera."""
    import importlib.util
    from pathlib import Path

    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    from launch.utilities import perform_substitutions
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.utilities import evaluate_parameters
    import yaml

    try:
        get_package_share_directory('orbbec_camera')
    except PackageNotFoundError:
        pytest.skip('Orbbec driver is not installed')
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'resolved_camera_launch', package / 'launch/gemini2.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    include = next(
        a
        for a in _unwrapped(module.launch_setup(context))
        if isinstance(a, IncludeLaunchDescription)
    )
    for name, value in include.launch_arguments:
        context.launch_configurations[name] = (
            perform_substitutions(context, value) if isinstance(value, list) else str(value)
        )
    upstream = include.launch_description_source.get_launch_description(context)
    for action in upstream.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)

    def components(actions):
        for action in actions:
            if isinstance(action, ComposableNodeContainer):
                yield from action._ComposableNodeContainer__composable_node_descriptions
            elif hasattr(action, 'get_sub_entities'):
                yield from components(action.get_sub_entities())

    camera = next(components(upstream.entities))
    parameters = {}
    for values in evaluate_parameters(context, camera.parameters):
        parameters.update(values)
    configured = yaml.safe_load((package / 'config/gemini2.yaml').read_text())[
        '/**/gemini2/gemini2'
    ]['ros__parameters']
    assert parameters['color_fps'] == configured['color_fps'] == 10
    assert parameters['depth_fps'] == configured['depth_fps'] == 5
    assert parameters['enable_colored_point_cloud'] is False
    assert parameters['enable_point_cloud'] is False


def test_gemini2_checks_depth_at_startup_and_reboots_the_camera(monkeypatch):
    import importlib.util
    from pathlib import Path

    from launch import LaunchContext
    from launch.actions import ExecuteProcess
    from launch_ros.substitutions import FindPackageShare

    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'lekiwi_gemini2_depth_check', root / 'launch/gemini2.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        FindPackageShare,
        'find',
        lambda self, package: str(root) if package == 'lekiwi_bringup' else '/unused/' + package,
    )
    context = LaunchContext()
    context.launch_configurations.update(
        enable_camera='true',
        pointcloud='false',
        frame_prefix='',
        pointcloud_decimation='2',
        serial_number='',
        usb_port='',
        ros_namespace='robot1',
    )
    watchers = [a for a in module.launch_setup(context) if isinstance(a, ExecuteProcess)]
    assert len(watchers) == 1
    command = ''.join(p.text for arg in watchers[0].cmd[2:] for p in arg)
    assert (
        '/robot1/gemini2/depth/image_raw' in command and '/robot1/gemini2/reboot_device' in command
    )
    assert 'timeout -s KILL 10' in command and 'while' not in command  # one check at start-up
    context.launch_configurations['ros_namespace'] = ''
    command = ''.join(
        p.text
        for arg in [a for a in module.launch_setup(context) if isinstance(a, ExecuteProcess)][
            0
        ].cmd[2:]
        for p in arg
    )
    assert ' /gemini2/depth/image_raw ' in command  # no namespace: unprefixed names
    context.launch_configurations['enable_camera'] = 'false'
    assert module.launch_setup(context) == []


class TestRejectedBeforeAnyNode:
    """Bad arguments must fail in lekiwi.launch.py itself, before it includes anything."""

    @pytest.mark.parametrize(
        'overrides',
        [
            {'fusion_mode': 'bogus'},
            {'mission': 'bogus'},
            {'mission': 'slam'},
            {'mission': 'amcl', 'map_name': 'does_not_exist'},
            {'wp_loops': '-1'},
            {'use_composition': 'maybe'},
        ],
    )
    def test_raises(self, overrides):
        with pytest.raises((RuntimeError, InvalidConditionExpressionError)):
            _validate_setup('lekiwi_bringup', 'lekiwi.launch.py', overrides)
