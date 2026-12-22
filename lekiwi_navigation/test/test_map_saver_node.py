#!/usr/bin/env python3
"""
Check that stale callbacks cannot change a newer save operation.

Node-level unit tests for MapSaverNode's save-generation guard: a save/serialize callback
whose gen no longer matches _save_generation must no-op instead of racing a newer save.
"""

from unittest.mock import MagicMock

from lekiwi_navigation.map_saver_node import MapSaverNode
import pytest
import yaml

# rclpy is initialized by conftest.py (session-scoped, idempotent).


@pytest.fixture
def node():
    n = MapSaverNode()
    n._save_client = MagicMock()
    n._serialize_client = MagicMock()
    yield n
    n.destroy_node()


def test_save_watchdog_ignores_a_stale_generation_and_clears_the_current_one(node):
    node._save_generation = 2
    node._saving = True
    node._save_watchdog = MagicMock()
    node._on_save_watchdog(gen=1)  # stale: nothing changes
    assert node._saving is True
    node._save_watchdog.cancel.assert_not_called()
    node._save_generation = 1
    node._on_save_watchdog(gen=1)  # current: the saving state is cleared
    assert node._saving is False
    assert node._save_watchdog is None


def test_save_done_ignores_a_stale_generation_and_serializes_the_current_one(node, tmp_path):
    node._save_generation = 2
    future = MagicMock()
    node._on_save_done(future, gen=1)  # stale: the result is not read and nothing is serialized
    future.result.assert_not_called()
    node._serialize_client.call_async.assert_not_called()

    node._save_generation = 1
    node._map_name = str(tmp_path / 'map')
    node._create_placeholder_filters = MagicMock()
    future.result.return_value = MagicMock(result=0)
    node._on_save_done(future, gen=1)  # current
    future.result.assert_called_once()
    node._create_placeholder_filters.assert_called_once()
    node._serialize_client.call_async.assert_called_once()


def test_serialize_done_ignores_a_stale_generation_and_finishes_the_current_one(node):
    node._save_generation = 2
    node._save_starting_pose = MagicMock()
    node._saving = True
    future = MagicMock()
    node._on_serialize_done(future, gen=1)  # stale: skips the starting pose and the clear
    future.result.assert_not_called()
    node._save_starting_pose.assert_not_called()
    assert node._saving is True  # _clear_saving() must not have run either

    node._save_generation = 1
    node._save_watchdog = None
    future.result.return_value = MagicMock(result=0)
    node._on_serialize_done(future, gen=1)  # current
    node._save_starting_pose.assert_called_once()
    assert node._saving is False


def test_frames_default_to_the_unprefixed_names(node):
    assert node.get_parameter('map_frame').value == 'map'
    assert node.get_parameter('base_frame').value == 'base_footprint'


def test_starting_pose_is_looked_up_between_the_configured_frames(node, tmp_path):
    from unittest.mock import patch

    from geometry_msgs.msg import TransformStamped
    from rclpy.parameter import Parameter

    for prefix in ('', 'robot1/'):
        node.set_parameters(
            [
                Parameter('map_frame', value=f'{prefix}map'),
                Parameter('base_frame', value=f'{prefix}base_footprint'),
            ]
        )
        node._map_name = str(tmp_path / 'map')
        pose = TransformStamped()
        pose.transform.translation.x, pose.transform.translation.y = 1.0, 2.0
        pose.transform.rotation.w = 1.0
        with patch(
            'lekiwi_navigation.map_saver_node.lookup_transform', return_value=pose
        ) as lookup:
            node._save_starting_pose()
        lookup.assert_called_once_with(f'{prefix}map', f'{prefix}base_footprint')
        assert yaml.safe_load((tmp_path / 'starting_pose.yaml').read_text()) == {
            'theta': 0.0,
            'x': 1.0,
            'y': 2.0,
        }
