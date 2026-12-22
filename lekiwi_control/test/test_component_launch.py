"""One hardware file selects independent optional groups in URDF and simulation."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


def _launch(overrides, tmp_path):
    path = Path(__file__).resolve().parents[1] / 'launch/control.launch.py'
    spec = importlib.util.spec_from_file_location('component_control_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump(overrides))
    context.launch_configurations.update(
        use_mock='true', hardware_config=str(config), frame_prefix=''
    )
    return module, context, config


# The full component matrix is owned by lekiwi_description's test_urdf_xacro.py; this layer only
# proves that the file reaches the xacro command: one run that changes nothing, one that removes
# a component.
@pytest.mark.parametrize('disabled', [None, 'gemini2'])
def test_hardware_file_reaches_xacro(disabled, tmp_path, monkeypatch):
    module, context, config = _launch({disabled: False} if disabled else {}, tmp_path)
    commands = []
    original = module.Command

    def record(command):
        commands.append(command)
        return original(command)

    monkeypatch.setattr(module, 'Command', record)
    module.launch_setup(context)
    args = dict(part.split(':=', 1) for part in commands[0][0].split() if ':=' in part)
    assert args['hardware_config'] == str(config)
    assert args['enable_camera'] == ('false' if disabled == 'gemini2' else 'true')
    assert not {'audio', 'laser', 'tof', 'speaker', 'tray', 'payload', 'rpi5'} & args.keys()


@pytest.mark.parametrize(
    'settings,expected',
    [
        ({'vl53l5cx': False}, {'lidar'}),
        ({'lidar': False}, {'tof'}),
        ({'lidar': False, 'vl53l5cx': False}, set()),
    ],
)
def test_simulation_uses_same_file_and_only_present_sensor_plugins(
    settings, expected, tmp_path, monkeypatch
):
    module, context, config = _launch(settings, tmp_path)
    context.launch_configurations.update(ros2_control_hardware_type='mujoco')
    commands, nodes = [], []
    monkeypatch.setattr(
        module.subprocess, 'run', lambda command, **kwargs: commands.append(command)
    )
    original = module.Node

    def record(**kwargs):
        nodes.append(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, 'Node', record)
    module.launch_setup(context)
    command = commands[0]
    assert command[command.index('--hardware-config') + 1] == str(config)
    control = next(node for node in nodes if node['package'] == 'mujoco_ros2_control')
    plugin_file = next(
        p for p in control['parameters'] if isinstance(p, str) and 'lekiwi_sensors_' in p
    )
    plugins = yaml.safe_load(Path(plugin_file).read_text())['/**']['ros__parameters'][
        'mujoco_plugins'
    ]
    plugin = plugins.get('mujoco_3d_lidar_plugin', {})
    assert {name for name in ('lidar', 'tof') if name in plugin} == expected
    names = {node.get('name') for node in nodes}
    assert ('laser_scan_filter_chain' in names) == ('lidar' in expected)
    assert ('tof_pointcloud' in names) == ('tof' in expected)


def test_profile_path_with_spaces_reaches_xacro(tmp_path, monkeypatch):
    import shlex
    import subprocess
    import xml.etree.ElementTree as ET

    module, context, config = _launch({'gemini2': False}, tmp_path)
    spaced = tmp_path / 'robot hardware profile.yaml'
    config.rename(spaced)
    context.launch_configurations['hardware_config'] = str(spaced)
    commands = []
    original = module.Command

    def record(command):
        commands.append(command)
        return original(command)

    monkeypatch.setattr(module, 'Command', record)
    module.launch_setup(context)
    args = shlex.split(commands[0][0])
    assert f'hardware_config:={spaced}' in args
    result = subprocess.run(args, capture_output=True, text=True, check=True)
    assert ET.fromstring(result.stdout).find("link[@name='gemini2_link']") is None


def test_without_a_lidar_commands_go_straight_to_the_base(tmp_path, monkeypatch):
    for lidar in (True, False):
        module, context, _ = _launch({'lidar': lidar}, tmp_path)
        nodes = []
        original = module.Node

        def record(original=original, nodes=nodes, **kwargs):
            nodes.append(kwargs)
            return original(**kwargs)

        monkeypatch.setattr(module, 'Node', record)
        module.launch_setup(context)
        support = next(n for n in nodes if n.get('executable') == 'control_support_node')
        params = support['parameters']
        overrides = [p for p in params if isinstance(p, dict) and 'output_topic' in p]
        assert overrides == ([] if lidar else [{'output_topic': 'base_controller/cmd_vel'}])


def test_imu_broadcaster_and_diagnostics_follow_the_imu_setting(tmp_path, monkeypatch):
    for imu in (True, False):
        module, context, _ = _launch({'imu': imu}, tmp_path)
        context.launch_configurations.update(diagnostics='true')
        nodes = []
        original = module.Node

        def record(original=original, nodes=nodes, **kwargs):
            nodes.append(kwargs)
            return original(**kwargs)

        monkeypatch.setattr(module, 'Node', record)
        module.launch_setup(context)
        spawned = {n['arguments'][0] for n in nodes if n.get('executable') == 'spawner'}
        assert ('imu_sensor_broadcaster' in spawned) == imu
        assert 'base_controller' in spawned
        assert any(n.get('name') == 'bno055_diagnostics' for n in nodes) == imu


def test_simulation_does_not_start_physical_diagnostic_nodes(tmp_path, monkeypatch):
    module, context, _ = _launch({}, tmp_path)
    context.launch_configurations.update(
        diagnostics='true', ros2_control_hardware_type='mujoco', mujoco_model='/unused/model.xml'
    )
    nodes = []
    original = module.Node

    def record(**kwargs):
        nodes.append(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, 'Node', record)
    actions = module.launch_setup(context)
    assert not any(node.get('name') == 'bno055_diagnostics' for node in nodes)
    from launch.actions import TimerAction

    assert not any(isinstance(action, TimerAction) for action in actions)


def test_model_builder_receives_the_frame_prefix(tmp_path, monkeypatch):
    for prefix in ('', 'robot1/'):
        module, context, _ = _launch({}, tmp_path)
        context.launch_configurations.update(
            ros2_control_hardware_type='mujoco', frame_prefix=prefix
        )
        commands = []
        monkeypatch.setattr(
            module.subprocess,
            'run',
            lambda command, commands=commands, **kwargs: commands.append(command),
        )
        module.launch_setup(context)
        command = commands[0]
        assert command[command.index('--frame-prefix') + 1] == prefix


@pytest.mark.parametrize('exit_code', [0, 1])
def test_spawner_exit_controls_startup(exit_code, tmp_path):
    from types import SimpleNamespace

    from launch.actions import EmitEvent

    module, context, _ = _launch({}, tmp_path)
    following = object()
    actions = module._continue_startup(
        SimpleNamespace(returncode=exit_code), context, actions=[following]
    )
    if exit_code == 0:
        assert actions == [following]
    else:
        assert any(isinstance(action, EmitEvent) for action in actions)
        assert following not in actions


def test_simulation_clock_is_the_standalone_default():
    path = Path(__file__).resolve().parents[1] / 'launch/control.launch.py'
    spec = importlib.util.spec_from_file_location('clock_control_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations['ros2_control_hardware_type'] = 'mujoco'
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['use_sim_time'].lower() == 'true'


def test_spawner_exit_during_shutdown_does_not_restart_the_stack(tmp_path):
    """Ignore a spawner interrupted by an already requested shutdown."""
    from types import SimpleNamespace

    module, _, _ = _launch({}, tmp_path)
    assert (
        module._continue_startup(
            SimpleNamespace(returncode=-2),
            SimpleNamespace(is_shutdown=True),
            actions=[object()],
        )
        == []
    )
