"""
Make the service introspection topics of the stack visible.

ROS publishes the calls and results of a service on `<service>/_service_event`, and hides a topic
whose last name part starts with an underscore: a client such as the Foxglove bridge only sees
these events with `include_hidden:=true`. The launch files remap each of them to
`<service>/service_event`, on every node that publishes or reads one, so they stay in step.
The rule is relative, so it follows the node's namespace.
"""

# Every service of the stack that reports its calls as introspection events.
EVENT_SERVICES = (
    'emergency_stop',  # sts_hardware_interface, or the simulated plugin
    'twist_switch',
    'waypoint_follow',
    'record_waypoint',
    'reset_waypoints',
    'save_map',
    'localization',
    'nav2_send_goal',
    'battery_low',  # ina260_battery_monitor
    'battery_critical',
    'battery_full',
    'charger_connected',
)


def public_service_event(service: str) -> tuple[str, str]:
    """Return the remapping from the hidden event topic of `service` to a visible one."""
    return (f'{service}/_service_event', f'{service}/service_event')


def public_service_events() -> list[tuple[str, str]]:
    """Return the remappings of every service in EVENT_SERVICES."""
    return [public_service_event(service) for service in EVENT_SERVICES]
