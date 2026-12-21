#!/usr/bin/env python3
"""
bool_toggle_node — generic SetBool toggle wrapper, configurable for any number of targets.

For each name listed in the 'toggles' parameter, exposes a std_srvs/srv/Trigger service that
flips an internal boolean and calls a target std_srvs/srv/SetBool service with the new value.
The flip only commits once the target service confirms success.

Each toggle also watches target_service's own _service_event introspection topic and keeps its
belief about current state in sync with every successful call to it, from any caller - not just
calls made through this node's own trigger_service. That closes two related gaps: a caller that
bypasses the toggle (e.g. Foxglove calling /waypoint_follow directly) can no longer desync it,
and if the target publishes its introspection with transient-local durability (see
STATE_SERVICE_QOS below, and the matching QoS on /emergency_stop, /twist_switch,
/waypoint_follow), a fresh toggle instance learns the target's real current state on startup
instead of blindly trusting initial_state. If the target isn't configured that way, this
subscription simply never receives anything and initial_state is used as before - a silent,
safe fallback, not a failure.

Parameters
----------
    toggles                   string[]  Names of toggles to create (each is a namespace below)
    <name>.trigger_service    string    Service this node exposes (std_srvs/srv/Trigger)
    <name>.target_service     string    Service this node calls (std_srvs/srv/SetBool)
    <name>.initial_state      bool      Assumed starting state, used until a real state event
                                         arrives (default: false)
    <name>.send_initial_state bool      Call the target once with initial_state at startup
                                         (default: true). False where a call has an effect.
    <name>.publish_status_topic string  Latched std_msgs/Bool that follows the state (default:
                                         '' = none). The e-stop sets it to emergency_stop_active,
                                         which twist_switch_node, waypoint_follow and
                                         nav2_send_goal read to refuse a call while it is on.

"""

import signal

from lekiwi_control.estop_watch import LATCHED_BOOL_QOS
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from service_msgs.msg import ServiceEventInfo
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBool_Event, Trigger

# Matches the QoS that /emergency_stop, /twist_switch, and /waypoint_follow configure on their
# own introspection (see sts_hardware_interface, twist_switch_node, waypoint_recorder_node).
# Requesting transient-local durability here is what makes replay work, not just a preference -
# a volatile request would connect fine but never receive the target's cached last event.
STATE_SERVICE_QOS = QoSProfile(
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    liveliness=LivelinessPolicy.AUTOMATIC,
    liveliness_lease_duration=Duration(seconds=1),
)


INITIAL_STATE_POLL_S = 1.0  # how often to check whether the target service is up
INITIAL_STATE_MAX_TRIES = 30  # give up after ~30 s (target never came up)


class BoolToggle:
    """One configured toggle: owns a Trigger server and a SetBool client."""

    def __init__(
        self,
        node: Node,
        name: str,
        trigger_service: str,
        target_service: str,
        initial_state: bool,
        send_initial_state: bool = True,
        publish_status_topic: str = '',
    ):
        """Create the Trigger server and SetBool client for this toggle."""
        self._node = node
        self._name = name
        self._active = initial_state
        self._target_service = target_service

        # The state as a latched Bool, for a node that cannot read the introspection events.
        self._status_pub = None
        if publish_status_topic:
            self._status_pub = node.create_publisher(
                Bool, publish_status_topic, LATCHED_BOOL_QOS
            )
            self._status_pub.publish(Bool(data=initial_state))

        # Needs its own reentrant group, not the default - the Trigger handler below calls
        # and awaits this same client, so the default group would hang after the first call.
        self._client = node.create_client(
            SetBool, target_service, callback_group=ReentrantCallbackGroup()
        )
        # rclpy accepts async service callbacks at runtime; create_service's stub only
        # declares the sync signature.
        node.create_service(
            Trigger,
            trigger_service,
            self._handle_trigger,  # pyright: ignore[reportArgumentType]
            # One group per toggle: a slow target must not hold up the other toggles (e-stop).
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        # (client_gid, sequence_number) -> request value, populated on REQUEST_RECEIVED and
        # consumed on RESPONSE_SENT - same correlation lekiwi_audio's indicator_node uses.
        self._pending_target_calls = {}
        node.create_subscription(
            SetBool_Event,
            f'{target_service}/_service_event',
            self._on_target_service_event,
            STATE_SERVICE_QOS,
        )

        # Call the target once with initial_state if nothing has called it, so its state is
        # readable from introspection.
        self._synced = False
        self._initial_sent = False
        self._initial_tries = 0
        if send_initial_state:
            self._initial_timer = node.create_timer(
                INITIAL_STATE_POLL_S, self._publish_initial_state
            )

        node.get_logger().info(
            f"toggle '{name}' ready: {trigger_service} -> {target_service} "
            f'(initial_state={initial_state})'
        )

    def _publish_initial_state(self) -> None:
        """
        Send the initial state unless an event has already established it.

        Send initial_state to the target once it is up, unless an event shows it was already
        set.
        """
        if self._synced or self._initial_sent or self._initial_tries >= INITIAL_STATE_MAX_TRIES:
            self._initial_timer.cancel()
            if not (self._synced or self._initial_sent):
                self._node.get_logger().warning(
                    f"toggle '{self._name}': {self._target_service} never came up; "
                    'initial state not sent'
                )
            return
        self._initial_tries += 1
        if not self._client.service_is_ready():
            return
        self._initial_timer.cancel()
        self._initial_sent = True
        req = SetBool.Request()
        req.data = self._active
        self._client.call_async(req).add_done_callback(self._on_initial_state_sent)

    def _on_initial_state_sent(self, future) -> None:
        """Log the outcome of the initial-state call."""
        result = future.result()
        if result is not None and result.success:
            self._node.get_logger().info(
                f"toggle '{self._name}': announced initial state "
                f'{self._target_service}={self._active}'
            )
        else:
            self._node.get_logger().error(
                f"toggle '{self._name}': initial state rejected by {self._target_service}"
            )

    def _on_target_service_event(self, msg: SetBool_Event) -> None:
        """Sync _active to every successful call to target_service, from any caller."""
        self._synced = True  # the target has already been called (or replayed its last call)
        key = (bytes(msg.info.client_gid), msg.info.sequence_number)

        if msg.info.event_type == ServiceEventInfo.REQUEST_RECEIVED:
            if msg.request:
                # generated service-event messages are plain lists at runtime; the stub
                # infers a non-indexable Set from the setter's isinstance narrowing.
                requested_state = msg.request[0].data  # pyright: ignore[reportIndexIssue]
                self._pending_target_calls[key] = requested_state
            if len(self._pending_target_calls) > 16:  # defensive cap, shouldn't normally fill
                self._pending_target_calls.pop(next(iter(self._pending_target_calls)), None)
            return

        if msg.info.event_type == ServiceEventInfo.RESPONSE_SENT:
            if key not in self._pending_target_calls or not msg.response:
                return
            request_value = self._pending_target_calls.pop(key)
            if not msg.response[0].success:  # pyright: ignore[reportIndexIssue]
                return
            if request_value != self._active:
                self._node.get_logger().info(
                    f"toggle '{self._name}': synced to {self._target_service} -> "
                    f'{"ACTIVE" if request_value else "INACTIVE"}'
                )
            self._set_active(request_value)

    def _set_active(self, value: bool) -> None:
        """Remember the state and publish it when the toggle has a status topic."""
        self._active = value
        if self._status_pub is not None:
            self._status_pub.publish(Bool(data=value))

    async def _handle_trigger(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Flip the toggle and call target_service with the new state."""
        new_state = not self._active

        if not self._client.service_is_ready():
            response.success = False
            response.message = (
                f"toggle '{self._name}': target service '{self._target_service}' not available"
            )
            self._node.get_logger().error(response.message)
            return response

        req = SetBool.Request()
        req.data = new_state
        result = await self._client.call_async(req)

        if result is None:
            response.success = False
            response.message = (
                f"toggle '{self._name}': target service call to '{self._target_service}' "
                'returned no response'
            )
            self._node.get_logger().error(response.message)
            return response

        if not result.success:
            response.success = False
            response.message = (
                f"toggle '{self._name}': target service rejected the request: {result.message}"
            )
            self._node.get_logger().error(response.message)
            return response

        # Only commit the flip once the target has confirmed it - keeps this node's belief
        # from drifting from the target's actual state on a failed call.
        self._set_active(new_state)
        response.success = True
        response.message = f"toggle '{self._name}' -> {'ACTIVE' if new_state else 'INACTIVE'}"
        self._node.get_logger().info(response.message)
        return response


class BoolToggleNode(Node):
    """Owns one BoolToggle per name listed in the 'toggles' parameter."""

    def __init__(self):
        """Declare the 'toggles' parameter and construct each configured BoolToggle."""
        super().__init__('bool_toggle_node')

        # Default ['']  rather than [] - rclpy can't infer an element type from a truly empty
        # list default. Filtered below.
        self.declare_parameter('toggles', [''])
        toggle_names = [name for name in self.get_parameter('toggles').value if name]

        self._toggles = []
        for name in toggle_names:
            self.declare_parameter(f'{name}.trigger_service', '')
            self.declare_parameter(f'{name}.target_service', '')
            self.declare_parameter(f'{name}.initial_state', False)
            self.declare_parameter(f'{name}.send_initial_state', True)
            self.declare_parameter(f'{name}.publish_status_topic', '')

            trigger_service = self.get_parameter(f'{name}.trigger_service').value
            target_service = self.get_parameter(f'{name}.target_service').value
            initial_state = self.get_parameter(f'{name}.initial_state').value
            send_initial_state = self.get_parameter(f'{name}.send_initial_state').value
            publish_status_topic = self.get_parameter(f'{name}.publish_status_topic').value

            if not trigger_service or not target_service:
                raise ValueError(f"toggle '{name}' is missing trigger_service or target_service")

            self._toggles.append(
                BoolToggle(
                    self,
                    name,
                    trigger_service,
                    target_service,
                    initial_state,
                    send_initial_state,
                    publish_status_topic,
                )
            )

        if not self._toggles:
            self.get_logger().warning('bool_toggle_node started with no toggles configured')


def main(args=None):
    """
    Initialize ROS, spin the support nodes and shut down cleanly.

    Initialize rclpy, spin BoolToggleNode, and shut down cleanly.
    """
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is
    # destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BoolToggleNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
