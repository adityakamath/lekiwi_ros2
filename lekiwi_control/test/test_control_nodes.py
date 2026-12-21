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
from lekiwi_control.estop_watch import EstopWatch, LATCHED_BOOL_QOS
from lekiwi_control.twist_switch_node import TeleopSwitchNode
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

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

    def test_twist_to_twiststamped(self, switch_node):
        """Twist input → TwistStamped output: header is added."""
        switch_node._output_stamped = True
        twist = Twist()
        twist.linear.x = 0.5
        result = switch_node._convert(twist, in_stamped=False)
        assert isinstance(result, TwistStamped)
        assert result.twist.linear.x == 0.5
        assert result.header.frame_id == switch_node._frame_id

    def test_twiststamped_to_twist(self, switch_node):
        """Convert TwistStamped input → Twist output: header is stripped."""
        switch_node._output_stamped = False
        ts = TwistStamped()
        ts.twist.linear.y = 0.3
        result = switch_node._convert(ts, in_stamped=True)
        assert isinstance(result, Twist)
        assert result.linear.y == 0.3

    def test_twiststamped_to_twiststamped(self, switch_node):
        """Convert TwistStamped → TwistStamped: frame_id is refreshed."""
        switch_node._output_stamped = True
        ts = TwistStamped()
        ts.twist.angular.z = 1.0
        ts.header.frame_id = 'old_frame'
        result = switch_node._convert(ts, in_stamped=True)
        assert isinstance(result, TwistStamped)
        assert result.header.frame_id == switch_node._frame_id
        assert result.twist.angular.z == 1.0

    def test_twist_to_twist_passthrough(self, switch_node):
        """Twist → Twist: message is returned unchanged."""
        switch_node._output_stamped = False
        twist = Twist()
        twist.linear.x = 0.1
        result = switch_node._convert(twist, in_stamped=False)
        assert isinstance(result, Twist)
        assert result.linear.x == 0.1


class TestTwistSwitchHandle:
    """Tests for the topic selection gate logic."""

    @pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
    @pytest.mark.parametrize('stamped', [False, True])
    @pytest.mark.parametrize(
        'field', ['linear.x', 'linear.y', 'linear.z', 'angular.x', 'angular.y', 'angular.z']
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

    def test_default_input_forwarded_when_not_switched(self, switch_node):
        """Messages from the default input (switched=False) are forwarded when not switched."""
        switch_node._switched = False
        published = []
        switch_node._pub.publish = lambda msg: published.append(msg)
        ts = TwistStamped()
        switch_node._handle(ts, switched=False, in_stamped=True)
        assert len(published) == 1

    def test_switched_input_blocked_when_not_switched(self, switch_node):
        """Messages from the switched input are blocked when mode is default."""
        switch_node._switched = False
        published = []
        switch_node._pub.publish = lambda msg: published.append(msg)
        ts = TwistStamped()
        switch_node._handle(ts, switched=True, in_stamped=True)
        assert len(published) == 0

    def test_switched_input_forwarded_when_switched(self, switch_node):
        """Messages from the switched input are forwarded when mode is switched."""
        switch_node._switched = True
        published = []
        switch_node._pub.publish = lambda msg: published.append(msg)
        ts = TwistStamped()
        switch_node._handle(ts, switched=True, in_stamped=True)
        assert len(published) == 1

    def test_default_input_blocked_when_switched(self, switch_node):
        """Messages from the default input are blocked when mode is switched."""
        switch_node._switched = True
        published = []
        switch_node._pub.publish = lambda msg: published.append(msg)
        ts = TwistStamped()
        switch_node._handle(ts, switched=False, in_stamped=True)
        assert len(published) == 0


class TestTwistSwitchCb:
    """Tests for the /twist_switch service callback."""

    def test_switch_to_switched(self, switch_node):
        switch_node._switched = False
        req = type('Req', (), {'data': True})()
        resp = type('Resp', (), {'success': None, 'message': ''})()
        result = switch_node._switch_cb(req, resp)
        assert switch_node._switched is True
        assert result.success is True

    def test_switch_to_default(self, switch_node):
        switch_node._switched = True
        req = type('Req', (), {'data': False})()
        resp = type('Resp', (), {'success': None, 'message': ''})()
        result = switch_node._switch_cb(req, resp)
        assert switch_node._switched is False
        assert result.success is True


class TestTwistSwitchEstop:
    """While the e-stop is on, the switch refuses a mode change and forwards nothing."""

    def test_refuses_the_switch_and_forwards_nothing_until_the_release(self, switch_node):
        published = []
        switch_node._pub.publish = published.append
        switch_node._estop._on_status(Bool(data=True))

        result = switch_node._switch_cb(SetBool.Request(data=True), SetBool.Response())
        assert result.success is False and 'emergency stop' in result.message
        assert switch_node._switched is False  # the mode did not change
        switch_node._handle(TwistStamped(), switched=False, in_stamped=True)
        assert published == []

        switch_node._estop._on_status(Bool(data=False))
        result = switch_node._switch_cb(SetBool.Request(data=True), SetBool.Response())
        assert result.success is True and switch_node._switched is True
        switch_node._handle(TwistStamped(), switched=True, in_stamped=True)
        assert len(published) == 1


def _spin(nodes, done, timeout=5.0):
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    try:
        import time

        deadline = time.monotonic() + timeout
        while not done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
    finally:
        for node in nodes:
            executor.remove_node(node)
    return done()


class TestEstopWatch:
    """EstopWatch follows the latched status topic, and an empty topic turns it off."""

    def test_follows_the_latched_status_topic_and_learns_it_late(self):
        publisher_node = rclpy.create_node('test_estop_watch_pub')
        watcher_node = rclpy.create_node('test_estop_watch_sub')
        try:
            publisher = publisher_node.create_publisher(
                Bool, 'emergency_stop_active', LATCHED_BOOL_QOS
            )
            publisher.publish(Bool(data=True))  # published before the watcher exists
            watch = EstopWatch(watcher_node)
            assert watch.active is False  # unknown until the first message
            assert _spin([publisher_node, watcher_node], lambda: watch.active)
            publisher.publish(Bool(data=False))
            assert _spin([publisher_node, watcher_node], lambda: not watch.active)
        finally:
            publisher_node.destroy_node()
            watcher_node.destroy_node()

    def test_an_empty_topic_switches_it_off(self):
        node = rclpy.create_node(
            'test_estop_watch_off',
            parameter_overrides=[Parameter('estop_status_topic', value='')],
        )
        try:
            watch = EstopWatch(node)
            assert node.count_subscribers('emergency_stop_active') == 0
            assert watch.active is False
        finally:
            node.destroy_node()


# ── BoolToggle state machine ──────────────────────────────────────────────────


class TestBoolToggleState:
    """Tests for the toggle state and initial_state logic."""

    def test_initial_state_false(self):
        """A toggle with initial_state=False starts inactive."""
        node = rclpy.create_node('test_bool_toggle_state_false')
        try:
            toggle = BoolToggle(node, 'test', '/trigger', '/target', initial_state=False)
            assert toggle._active is False
        finally:
            node.destroy_node()

    def test_initial_state_true(self):
        """A toggle with initial_state=True starts active."""
        node = rclpy.create_node('test_bool_toggle_state_true')
        try:
            toggle = BoolToggle(node, 'test2', '/trigger2', '/target2', initial_state=True)
            assert toggle._active is True
        finally:
            node.destroy_node()


class TestBoolToggleStatusTopic:
    """A toggle with publish_status_topic publishes its state, latched, on every change."""

    def test_publishes_the_initial_state_and_each_change(self):
        node = rclpy.create_node('test_toggle_status')
        watcher = rclpy.create_node('test_toggle_status_watcher')
        seen = []
        try:
            toggle = BoolToggle(
                node,
                'status',
                '/status_trigger',
                '/status_target',
                initial_state=False,
                publish_status_topic='status_active',
            )
            watcher.create_subscription(
                Bool, 'status_active', lambda msg: seen.append(msg.data), LATCHED_BOOL_QOS
            )
            assert _spin([node, watcher], lambda: seen == [False])
            toggle._set_active(True)
            assert _spin([node, watcher], lambda: seen == [False, True])
        finally:
            node.destroy_node()
            watcher.destroy_node()

    def test_publishes_nothing_without_a_status_topic(self):
        node = rclpy.create_node('test_toggle_no_status')
        try:
            toggle = BoolToggle(node, 'quiet', '/quiet_trigger', '/quiet_target', False)
            assert toggle._status_pub is None
            toggle._set_active(True)  # must not raise
            assert toggle._active is True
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
        # The e-stop state is published for the nodes that refuse a call while it is on.
        estop = cfg['/**/bool_toggle_node']['ros__parameters']['emergency_stop']
        assert estop['publish_status_topic'] == 'emergency_stop_active'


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

    def test_initial_state_is_released(self, collision_node):
        assert collision_node._last_state is False

    def test_press_updates_last_state(self, collision_node):
        collision_node._joy_callback(_pressed())
        assert collision_node._last_state is True

    def test_hold_does_not_change_last_state(self, collision_node):
        collision_node._joy_callback(_pressed())
        collision_node._joy_callback(_pressed())  # same state
        assert collision_node._last_state is True  # still True

    def test_release_updates_last_state(self, collision_node):
        collision_node._joy_callback(_pressed())
        collision_node._joy_callback(_released())
        assert collision_node._last_state is False

    def test_out_of_range_button_ignored(self, collision_node):
        collision_node._joy_callback(_joy([]))  # empty buttons list
        assert collision_node._last_state is False  # unchanged

    def test_press_calls_set_enabled_false(self, collision_node):
        """On press, _set_enabled(False) disables the collision stop."""
        calls = []
        collision_node._set_enabled = lambda enabled: calls.append(enabled)
        collision_node._joy_callback(_pressed())
        assert calls == [False]

    def test_release_calls_set_enabled_true(self, collision_node):
        """On release, _set_enabled(True) re-enables the collision stop."""
        # First press so _last_state=True, then patch, then release.
        collision_node._joy_callback(
            _pressed()
        )  # state -> True (service_is_ready=False so no call)
        calls = []
        collision_node._set_enabled = lambda enabled: calls.append(enabled)
        collision_node._joy_callback(_released())
        assert calls == [True]


class TestCollisionToggleUnavailableTarget:
    """
    Check that the toggle can run while its target is unavailable.

    collision_monitor (or any target_node) doesn't need to exist for this node to run - e.g.
    lekiwi_navigation isn't launched at all.

    _set_enabled must no-op, not raise, and must not spam a warning on every /joy button edge.
    """

    def test_set_enabled_is_noop_without_target(self, collision_node):
        collision_node._set_enabled(True)  # must not raise
        collision_node._client.call_async.assert_not_called()

    def test_warns_once_per_outage(self, collision_node):
        """Repeated calls while unavailable log only once, not on every call."""
        warnings = []
        collision_node.get_logger().warning = lambda msg: warnings.append(msg)
        collision_node._set_enabled(True)
        collision_node._set_enabled(False)
        collision_node._set_enabled(True)
        assert len(warnings) == 1

    def test_rewarns_after_recovery(self, collision_node):
        """Once the target becomes available, a later outage warns again."""
        warnings = []
        collision_node.get_logger().warning = lambda msg: warnings.append(msg)
        collision_node._set_enabled(True)  # unavailable -> warns once
        collision_node._client.service_is_ready.return_value = True
        collision_node._set_enabled(True)  # available -> resets the flag
        collision_node._client.service_is_ready.return_value = False
        collision_node._set_enabled(True)  # unavailable again -> warns again
        assert len(warnings) == 2
