#!/usr/bin/env python3
"""
Node-level unit tests for lekiwi_audio's IndicatorNode.

Uses rclpy directly (no launch_testing, no live service graph) by initializing
rclpy once per session via a session-scoped fixture (conftest.py). Tests
exercise pure logic methods that don't require a live ROS graph - no service
calls, no subscribers actually firing.
"""

from action_msgs.msg import GoalStatus, GoalStatusArray
from lekiwi_audio.indicator_node import _phrase_filename, GoalStatusWatcher, IndicatorNode
from lekiwi_audio.render_phrases import phrase_filename as render_phrase_filename
import pytest

# rclpy is initialized by conftest.py (session-scoped, idempotent).


@pytest.fixture
def node():
    """Create an IndicatorNode with default parameters and destroy it after the test."""
    n = IndicatorNode()
    yield n
    n.destroy_node()


class TestPhraseFilenameConsistency:
    """
    Verify the two independent hash implementations always agree.

    indicator_node._phrase_filename() and render_phrases.phrase_filename()
    must always agree - they're the only link between build-time rendering
    and runtime lookup, with no separate manifest file.
    """

    def test_filenames_agree_and_differ_per_phrase(self):
        for phrase in ('Emergency stop enabled', 'Waypoint recorded', 'Error'):
            assert _phrase_filename(phrase) == render_phrase_filename(phrase)
        assert _phrase_filename('Teleop mode') != _phrase_filename('Navigation mode')


class TestPhraseFor:

    def test_configured_phrases(self, node):
        assert node._phrase_for('emergency_stop', True, True) == 'Emergency stop enabled'
        assert node._phrase_for('emergency_stop', False, True) == 'Emergency stop disabled'

    def test_silence_and_error_fallbacks(self, node):
        # /record_waypoint's false case is a deliberate no-op (confirmed in the real handler) -
        # no phrase configured, nothing should be announced.
        assert node._phrase_for('record_waypoint', False, True) is None
        assert node._phrase_for('record_waypoint', True, False) == 'Error'
        # /reset_waypoints has no explicit "failure" key in phrases.yaml - should still
        # announce something rather than go silent.
        assert node._phrase_for('reset_waypoints', True, False) == 'Error'
        assert node._phrase_for('/not_a_real_service', True, True) is None


def _make_status(status_code, goal_id_byte):
    """Build a single GoalStatus entry for testing."""
    status = GoalStatus()
    status.status = status_code
    status.goal_info.goal_id.uuid = [goal_id_byte] * 16
    return status


def _status_array(status_code, goal_id_byte):
    """
    Build a callback that speaks resolved goal-status phrases.

    Build a GoalStatusArray with one GoalStatus entry for testing.
    """
    msg = GoalStatusArray()
    msg.status_list = [_make_status(status_code, goal_id_byte)]
    return msg


_NAV_GOAL_PHRASES = {
    'success': 'Goal reached',
    'failure': 'Goal failed',
    'canceled': 'Goal canceled',
}


class TestGoalStatusWatcher:
    """GoalStatusWatcher is plain Python - no rclpy Node needed to exercise its logic."""

    def test_which_states_speak(self):
        watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
        assert watcher.resolve(_status_array(GoalStatus.STATUS_SUCCEEDED, 1)) == ['Goal reached']
        assert watcher.resolve(_status_array(GoalStatus.STATUS_ABORTED, 2)) == ['Goal failed']
        assert watcher.resolve(_status_array(GoalStatus.STATUS_EXECUTING, 3)) == []
        silent = GoalStatusWatcher('nav_goal', {})  # no phrase entry: silent
        assert silent.resolve(_status_array(GoalStatus.STATUS_SUCCEEDED, 1)) == []

    def test_a_goal_is_announced_once(self):
        watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
        msg = _status_array(GoalStatus.STATUS_SUCCEEDED, 1)
        assert watcher.resolve(msg) == ['Goal reached']
        assert watcher.resolve(msg) == []  # same goal republished - must not double-announce
        assert watcher.resolve(_status_array(GoalStatus.STATUS_ABORTED, 2)) == ['Goal failed']

    def test_many_listed_goals_are_each_spoken_once(self):
        watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
        msg = GoalStatusArray()
        msg.status_list = [_make_status(GoalStatus.STATUS_SUCCEEDED, i) for i in range(40)]
        assert len(watcher.resolve(msg)) == 40
        assert watcher.resolve(msg) == []

    def test_canceled_goals(self):
        watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
        assert watcher.resolve(_status_array(GoalStatus.STATUS_CANCELED, 1)) == ['Goal canceled']
        # A newer goal is already ACCEPTED/EXECUTING alongside the CANCELED one - this is the
        # action server preempting the old goal, not a deliberate stop.
        watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
        msg = GoalStatusArray()
        msg.status_list = [
            _make_status(GoalStatus.STATUS_CANCELED, 1),
            _make_status(GoalStatus.STATUS_EXECUTING, 2),
        ]
        assert watcher.resolve(msg) == []  # goal 1 superseded, marked handled, stays silent
        # Once the successor finishes, the superseded cancel is not announced again.
        assert watcher.resolve(_status_array(GoalStatus.STATUS_SUCCEEDED, 2)) == ['Goal reached']

    def test_aborted_goal_is_silent_only_when_a_newer_goal_is_active(self):
        # Nav2 aborts (not cancels) the goal it preempts.
        for other_stamp, expected in [(20, []), (5, ['Goal failed'])]:
            watcher = GoalStatusWatcher('nav_goal', _NAV_GOAL_PHRASES)
            msg = GoalStatusArray()
            msg.status_list = [
                _status_array(GoalStatus.STATUS_ABORTED, 1).status_list[0],
                _status_array(GoalStatus.STATUS_EXECUTING, 2).status_list[0],
            ]
            msg.status_list[0].goal_info.stamp.sec = 10
            msg.status_list[1].goal_info.stamp.sec = other_stamp
            assert watcher.resolve(msg) == expected, other_stamp


class TestIndicatorNodeGoalWatcherWiring:
    """
    Check watcher configuration and subscription wiring.

    Confirms IndicatorNode builds watchers from parameters/phrases.yaml and wires them
    up.
    """

    def test_default_nav_goal_watcher_is_built(self, node):
        assert 'nav_goal' in node._goal_watchers

    def test_callback_speaks_resolved_phrases(self, node, monkeypatch):
        spoken = []
        monkeypatch.setattr(node._speech, 'speak', spoken.append)
        callback = node._make_goal_status_callback(node._goal_watchers['nav_goal'])
        callback(_status_array(GoalStatus.STATUS_SUCCEEDED, 1))
        assert spoken == ['Goal reached']


@pytest.mark.parametrize(
    'value,success,expected',
    [
        (True, True, ['Sending navigation goal']),
        (True, False, ['Navigation goal rejected']),
        (False, True, []),
        (False, False, []),
    ],
)
def test_nav2_submission_event_announcements(node, monkeypatch, value, success, expected):
    from lekiwi_audio.indicator_node import DEFAULT_SERVICES, DEFAULT_STATE_SERVICES
    from service_msgs.msg import ServiceEventInfo
    from std_srvs.srv import SetBool, SetBool_Event

    assert 'nav2_send_goal' in DEFAULT_SERVICES
    assert 'nav2_send_goal' not in DEFAULT_STATE_SERVICES
    spoken = []
    monkeypatch.setattr(node._speech, 'speak', spoken.append)
    callback = node._make_callback('nav2_send_goal')
    request = SetBool_Event()
    request.info.event_type = ServiceEventInfo.REQUEST_RECEIVED
    request.info.sequence_number = 42
    request.request = [SetBool.Request(data=value)]
    response = SetBool_Event()
    response.info.event_type = ServiceEventInfo.RESPONSE_SENT
    response.info.sequence_number = 42
    response.response = [SetBool.Response(success=success)]
    callback(response)  # unmatched response must be silent
    assert spoken == []
    callback(request)
    assert spoken == []
    callback(response)
    callback(response)  # duplicate response must not repeat the phrase
    assert spoken == expected
