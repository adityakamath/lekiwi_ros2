#!/usr/bin/env python3
"""
Check that stale navigation feedback is ignored.

Node-level unit tests for WaypointRecorderNode's _on_nav_feedback guard: feedback arriving
while paused for an external-detour handoff must not be attributed to patrol progress.
"""

from unittest.mock import MagicMock

from lekiwi_navigation.waypoint_recorder_node import WaypointRecorderNode
import pytest
from std_srvs.srv import SetBool

# rclpy is initialized by conftest.py (session-scoped, idempotent).


@pytest.fixture
def node():
    n = WaypointRecorderNode()
    yield n
    n.destroy_node()


def test_feedback_is_attributed_only_while_actively_patrolling(node):
    msg = MagicMock()
    node._goal_handle = None  # not patrolling
    node._on_nav_feedback(msg)
    assert node._latest_nav_feedback is None
    node._goal_handle = MagicMock()  # paused for a detour
    node._resume_timer = MagicMock()
    node._on_nav_feedback(msg)
    assert node._latest_nav_feedback is None
    node._resume_timer = None  # actively patrolling
    node._publish_diagnostics = MagicMock()
    node._on_nav_feedback(msg)
    assert node._latest_nav_feedback is msg.feedback
    node._publish_diagnostics.assert_called_once()


def test_frames_default_to_the_unprefixed_names(node):
    assert node.get_parameter('frame_id').value == 'map'
    assert node.get_parameter('base_frame').value == 'base_footprint'


def test_waypoint_is_recorded_between_the_configured_frames(node):
    from unittest.mock import patch

    from geometry_msgs.msg import TransformStamped
    from std_srvs.srv import SetBool

    for prefix in ('', 'robot1/'):
        node._frame_id = f'{prefix}map'
        node._base_frame = f'{prefix}base_footprint'
        node._goal_handle = None
        pose = TransformStamped()
        pose.transform.translation.x, pose.transform.translation.y = 1.0, 2.0
        pose.transform.rotation.w = 1.0
        with patch(
            'lekiwi_navigation.waypoint_recorder_node.lookup_transform', return_value=pose
        ) as lookup:
            response = node._handle_record(SetBool.Request(data=True), SetBool.Response())
        lookup.assert_called_once_with(f'{prefix}map', f'{prefix}base_footprint')
        assert response.success
        assert node._waypoints[-1].header.frame_id == f'{prefix}map'


@pytest.mark.parametrize('count, passes', [(1, 1), (2, 2**32 - 1)])
def test_only_two_or_more_waypoints_loop(node, count, passes):
    node._number_of_loops = 0
    node._waypoints = [object()] * count
    assert node._total_passes() == passes


class TestEstop:

    def test_a_patrol_start_is_refused_while_e_stopped_and_a_stop_is_not(self, node):
        node._estop.active = True
        node._start_patrol = MagicMock()
        node._stop_patrol = MagicMock(side_effect=lambda response: response)
        result = node._handle_set_following(SetBool.Request(data=True), SetBool.Response())
        assert result.success is False and 'emergency stop' in result.message
        node._start_patrol.assert_not_called()
        node._handle_set_following(SetBool.Request(data=False), SetBool.Response())
        node._stop_patrol.assert_called_once()  # stopping stays possible

    def test_a_patrol_start_goes_through_when_the_e_stop_is_off(self, node):
        node._start_patrol = MagicMock(side_effect=lambda response: response)
        node._handle_set_following(SetBool.Request(data=True), SetBool.Response())
        node._start_patrol.assert_called_once()
