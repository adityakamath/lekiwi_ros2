#!/usr/bin/env python3
"""
Node-level unit tests for lekiwi_control Python nodes.

Uses rclpy directly (no hardware, no launch_testing) by initializing rclpy once
per session via a session-scoped fixture. Tests exercise pure logic methods that
do not require a live ROS graph (no service calls, no subscribers).

Nodes under test:
  - TeleopSwitchNode     (_convert, _handle, _switch_cb)
  - BoolToggleNode       (configuration loading, toggle state)
  - CollisionToggleNode  (button edge detection)
"""

from unittest.mock import MagicMock

from geometry_msgs.msg import Twist, TwistStamped
from lekiwi_control.bool_toggle_node import BoolToggle
from lekiwi_control.collision_toggle_node import CollisionToggleNode
from lekiwi_control.twist_switch_node import TeleopSwitchNode
import pytest
import rclpy
from sensor_msgs.msg import Joy

# rclpy is initialized by conftest.py (session-scoped, idempotent).

# ── TeleopSwitchNode._convert ─────────────────────────────────────────────────


@pytest.fixture
def switch_node():
    """Create a TeleopSwitchNode with default parameters and destroy it after the test."""
    node = TeleopSwitchNode()
    yield node
    node.destroy_node()


class TestTwistSwitchConvert:
    """Tests for the Twist/TwistStamped conversion logic."""

    def test_every_combination_of_input_and_output_type(self, switch_node):
        # Twist -> TwistStamped: the header is added.
        switch_node._output_stamped = True
        twist = Twist()
        twist.linear.x = 0.5
        result = switch_node._convert(twist, in_stamped=False)
        assert isinstance(result, TwistStamped)
        assert result.twist.linear.x == 0.5
        assert result.header.frame_id == switch_node._frame_id

        # TwistStamped -> TwistStamped: the frame_id is refreshed.
        stamped = TwistStamped()
        stamped.twist.angular.z = 1.0
        stamped.header.frame_id = 'old_frame'
        result = switch_node._convert(stamped, in_stamped=True)
        assert isinstance(result, TwistStamped)
        assert result.header.frame_id == switch_node._frame_id
        assert result.twist.angular.z == 1.0

        # TwistStamped -> Twist: the header is stripped.
        switch_node._output_stamped = False
        stamped = TwistStamped()
        stamped.twist.linear.y = 0.3
        result = switch_node._convert(stamped, in_stamped=True)
        assert isinstance(result, Twist)
        assert result.linear.y == 0.3

        # Twist -> Twist: the message is returned unchanged.
        twist = Twist()
        twist.linear.x = 0.1
        result = switch_node._convert(twist, in_stamped=False)
        assert isinstance(result, Twist)
        assert result.linear.x == 0.1


class TestTwistSwitchHandle:
    """Tests for the topic selection gate logic."""

    # Every bad value and field takes the same branch of _handle: two values, both message
    # types, and the field rotating through a linear and an angular component are enough.
    @pytest.mark.parametrize(
        'bad, stamped, field',
        [
            (float('nan'), False, 'linear.x'),
            (float('inf'), False, 'angular.z'),
            (float('nan'), True, 'angular.x'),
            (-float('inf'), True, 'linear.z'),
        ],
    )
    def test_nonfinite_velocity_is_rejected(self, switch_node, bad, stamped, field):
        switch_node._switched = False
        switch_node._pub.publish = MagicMock()
        message = TwistStamped() if stamped else Twist()
        twist = message.twist if stamped else message
        vector, axis = field.split('.')
        setattr(getattr(twist, vector), axis, bad)
        switch_node._handle(message, switched=False, in_stamped=stamped)
        switch_node._pub.publish.assert_not_called()

    @pytest.mark.parametrize('switched', [False, True])
    def test_only_the_selected_input_is_forwarded(self, switch_node, switched):
        """Messages are forwarded only from the input that matches the current mode."""
        switch_node._switched = switched
        published = []
        switch_node._pub.publish = lambda msg: published.append(msg)
        switch_node._handle(TwistStamped(), switched=switched, in_stamped=True)
        assert len(published) == 1  # the selected input passes
        switch_node._handle(TwistStamped(), switched=not switched, in_stamped=True)
        assert len(published) == 1  # the other one is blocked


class TestTwistSwitchCb:
    """Tests for the /twist_switch service callback."""

    def test_service_switches_both_ways(self, switch_node):
        for requested in (True, False):
            switch_node._switched = not requested
            req = type('Req', (), {'data': requested})()
            resp = type('Resp', (), {'success': None, 'message': ''})()
            result = switch_node._switch_cb(req, resp)
            assert switch_node._switched is requested
            assert result.success is True


# ── BoolToggle state machine ──────────────────────────────────────────────────


class TestBoolToggleState:
    """Tests for the toggle state and initial_state logic."""

    @pytest.mark.parametrize('initial', [False, True])
    def test_toggle_starts_in_its_initial_state(self, initial):
        node = rclpy.create_node(f'test_bool_toggle_state_{initial}')
        try:
            toggle = BoolToggle(node, 'test', '/trigger', '/target', initial_state=initial)
            assert toggle._active is initial
        finally:
            node.destroy_node()


class TestBoolToggleInitialState:
    """
    Check that the initial toggle state is announced once.

    The toggle announces its initial state once, so introspection has something to
    replay.
    """

    class _Client:

        def __init__(self, ready):
            self.ready, self.calls = ready, []

        def service_is_ready(self):
            return self.ready

        def call_async(self, req):
            self.calls.append(req.data)
            return type('F', (), {'add_done_callback': lambda self, cb: None})()

    def _toggle(self, name, initial_state, ready=True):
        node = rclpy.create_node(f'test_initial_{name}')
        toggle = BoolToggle(
            node, name, f'/{name}_trigger', f'/{name}_target', initial_state=initial_state
        )
        toggle._client = self._Client(ready)
        return node, toggle

    def test_sends_initial_state_once_when_target_is_up(self):
        node, toggle = self._toggle('up', True)
        try:
            toggle._publish_initial_state()
            toggle._publish_initial_state()
            assert toggle._client.calls == [True]
        finally:
            node.destroy_node()

    def test_waits_until_target_is_ready(self):
        node, toggle = self._toggle('wait', False, ready=False)
        try:
            toggle._publish_initial_state()
            assert toggle._client.calls == []
            toggle._client.ready = True
            toggle._publish_initial_state()
            assert toggle._client.calls == [False]
        finally:
            node.destroy_node()

    def test_skips_when_an_event_shows_the_target_was_already_called(self):
        node, toggle = self._toggle('seen', False)
        try:
            toggle._synced = True
            toggle._publish_initial_state()
            assert toggle._client.calls == []
        finally:
            node.destroy_node()


class TestBoolToggleNodeConfig:
    """Tests that BoolToggleNode reads toggles config correctly."""

    def test_emergency_stop_toggle_configured(self):
        """Check that BoolToggleNode with teleop config must have the emergency_stop toggle."""
        import os

        params_file = os.path.join(
            os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config', 'toggles.yaml'
        )
        import yaml

        cfg = yaml.safe_load(open(params_file))
        toggle_names = cfg['/**/bool_toggle_node']['ros__parameters']['toggles']
        assert 'emergency_stop' in toggle_names
        assert 'twist_switch' in toggle_names
        assert 'waypoint_follow' in toggle_names


# ── CollisionToggleNode ─────────────────────────────────────────────────────

_BUTTON = 10  # R1, matches collision_toggle.yaml


def _joy(buttons):
    msg = Joy()
    msg.buttons = list(buttons)
    return msg


def _pressed():
    """Joy message with button 10 pressed."""
    return _joy([0] * _BUTTON + [1])


def _released():
    """Joy message with all buttons released (including button 10)."""
    return _joy([0] * (_BUTTON + 1))


@pytest.fixture
def collision_node():
    n = CollisionToggleNode()
    # Replace client so _set_enabled does not try to contact a live service.
    mock_client = MagicMock()
    mock_client.service_is_ready.return_value = False
    n._client = mock_client
    yield n
    n.destroy_node()


class TestCollisionToggleButtonEdge:
    """Tests the _last_state gating inside _joy_callback."""

    def test_last_state_follows_the_button(self, collision_node):
        assert collision_node._last_state is False  # initial state is released
        collision_node._joy_callback(_pressed())
        assert collision_node._last_state is True
        collision_node._joy_callback(_pressed())  # holding does not change it
        assert collision_node._last_state is True
        collision_node._joy_callback(_released())
        assert collision_node._last_state is False
        collision_node._joy_callback(_joy([]))  # an out-of-range button is ignored
        assert collision_node._last_state is False

    def test_press_disables_and_release_enables_the_collision_stop(self, collision_node):
        calls = []
        collision_node._set_enabled = lambda enabled: calls.append(enabled)
        collision_node._joy_callback(_pressed())
        assert calls == [False]
        collision_node._joy_callback(_released())
        assert calls == [False, True]


class TestCollisionToggleUnavailableTarget:
    """
    Check that the toggle can run while its target is unavailable.

    collision_monitor (or any target_node) doesn't need to exist for this node to run - e.g.
    lekiwi_navigation isn't launched at all.

    _set_enabled must no-op, not raise, and must not spam a warning on every /joy button edge.
    """

    def test_noop_and_warns_once_per_outage(self, collision_node):
        warnings = []
        collision_node.get_logger().warning = lambda msg: warnings.append(msg)
        collision_node._set_enabled(True)  # must not raise
        collision_node._client.call_async.assert_not_called()
        collision_node._set_enabled(False)
        collision_node._set_enabled(True)
        assert len(warnings) == 1  # one warning for the whole outage
        collision_node._client.service_is_ready.return_value = True
        collision_node._set_enabled(True)  # available -> resets the flag
        collision_node._client.service_is_ready.return_value = False
        collision_node._set_enabled(True)  # unavailable again -> warns again
        assert len(warnings) == 2
