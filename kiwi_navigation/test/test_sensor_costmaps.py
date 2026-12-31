"""Check that depth and ceiling octomaps remain separate from Nav2 planning."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]


def _module():
    spec = importlib.util.spec_from_file_location(
        'navigation_under_test', PKG / 'launch/navigation.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _built(costmaps, frame_prefix=''):
    entities = _module().generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(costmaps=costmaps, frame_prefix=frame_prefix)
    return next(e for e in entities if isinstance(e, OpaqueFunction)).execute(context)


def test_each_requested_map_gets_an_octomap_server_in_its_own_namespace():
    actions = _built('depth_costmap,ceiling_costmap')
    assert all(isinstance(a, Node) for a in actions)
    assert [(a.node_package, a.node_executable) for a in actions] == [
        ('octomap_server', 'octomap_server_node')
    ] * 2
    assert sorted(
        ''.join(getattr(part, 'text', part) for part in a._Node__node_namespace) for a in actions
    ) == ['ceiling_costmap', 'depth_costmap']


def test_nothing_is_launched_without_a_requested_map_and_unknown_names_fail():
    assert _built('') == []
    with pytest.raises(RuntimeError, match='unknown costmaps'):
        _built('lidar_costmap')


def test_override_file_has_no_yaml_aliases_which_ros_cannot_parse():
    text = yaml.dump(_module().frame_overrides(['depth_costmap', 'ceiling_costmap'], 'robot1/'))
    assert '&' not in text and '*id' not in text
    assert (
        yaml.safe_load(text)['/**/ceiling_costmap/octomap_server']['ros__parameters']['frame_id']
        == 'robot1/odom'
    )


def test_maps_are_3d_from_point_clouds_and_nav2_reads_only_the_lidar():
    cfg = yaml.safe_load((PKG / 'config/nav2/sensor_octomaps.yaml').read_text())
    for name in ('depth_costmap', 'ceiling_costmap'):
        params = cfg[f'/**/{name}/octomap_server']['ros__parameters']
        assert params['resolution'] > 0 and params['sensor_model.max_range'] > 0
    nav2 = yaml.safe_load((PKG / 'config/nav2/nav2.yaml').read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        params = nav2[f'/**/{costmap}'][costmap]['ros__parameters']
        assert params['obstacle_layer']['observation_sources'] == 'scan'
        assert not any(
            'depth' in plugin or 'tof' in plugin or 'ceiling' in plugin
            for plugin in params['plugins']
        )
    assert nav2['/**/collision_monitor']['ros__parameters']['observation_sources'] == ['scan']
