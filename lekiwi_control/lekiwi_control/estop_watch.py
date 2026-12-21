"""
Follow the emergency stop through the latched Bool that bool_toggle_node publishes.

The e-stop is served by the motor driver (or the simulated plugin), outside these packages.
bool_toggle_node reads its introspection events and republishes the state on
`emergency_stop_active` (config/toggles.yaml). A node that must refuse to switch modes while
the e-stop is on watches that topic with EstopWatch.

The state is "off" until the first message arrives: without bool_toggle_node (or with
`estop_status_topic:=''`) nothing is refused.
"""

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

# Reliable + transient-local, as bool_toggle_node publishes it: a node that starts late learns
# the current state on connect instead of waiting for the next change.
LATCHED_BOOL_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# The message of a refused service call.
ESTOP_REFUSAL = 'Refused: the emergency stop is on; release it first.'


class EstopWatch:
    """The e-stop state of one node: `active` is true while the emergency stop is on."""

    def __init__(self, node: Node, default_topic: str = 'emergency_stop_active'):
        """
        Declare the `estop_status_topic` parameter and subscribe to it.

        The topic is relative, so it follows the node's namespace. An empty topic switches the
        check off.
        """
        self.active = False
        node.declare_parameter('estop_status_topic', default_topic)
        topic = node.get_parameter('estop_status_topic').value
        if topic:
            node.create_subscription(Bool, topic, self._on_status, LATCHED_BOOL_QOS)

    def _on_status(self, msg: Bool) -> None:
        self.active = bool(msg.data)
