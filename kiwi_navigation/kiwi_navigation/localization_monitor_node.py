#!/usr/bin/env python3
"""
localization_monitor_node — say whether the robot knows where it is.

/localization_state (std_msgs/String, latched) is one of:

    mapping     no localiser is running
    localizing  a localiser runs, and there is no verdict yet
    localized   the LiDAR scans lie on the walls of the map
    lost        they do not

Neither slam_toolbox nor AMCL reports this, so it is measured: the share of each scan's points
that land within two cells of an occupied cell, at the pose that TF gives. The map is the first
one received after localization starts, because slam_toolbox may later add recent scans to it.

A localiser is one that listens on /initialpose. The scan, map and TF subscriptions exist only
while there is one: decoding them costs CPU that mapping does not need to spend.
"""

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

# How long, in seconds, a verdict must hold before it is reported.
HOLD = {'localized': 1.0, 'localizing': 2.0, 'lost': 3.0}
SCAN_PERIOD = 0.5   # s, at most one scan is judged in this time
SCAN_TIMEOUT = 3.0  # s without a judged scan before the verdict is dropped
REACH = 2           # cells between a point and a wall that still count as on it
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    """Return the heading of a quaternion."""
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def walls(grid):
    """Return the occupied cells of an OccupancyGrid, each grown by REACH cells."""
    cells = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width) >= 50
    padded = np.pad(cells, REACH)
    grown = np.zeros_like(cells)
    for dy in range(2 * REACH + 1):
        for dx in range(2 * REACH + 1):
            grown |= padded[dy:dy + cells.shape[0], dx:dx + cells.shape[1]]
    return grown


def scan_fit(near_walls, info, scan, transform):
    """Return the share of the scan's points that are on a wall; None for an empty scan."""
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = (ranges > scan.range_min) & (ranges < scan.range_max)
    if not valid.any():
        return None
    px = ranges[valid] * np.cos(angles[valid])
    py = ranges[valid] * np.sin(angles[valid])
    t, q = transform.translation, transform.rotation
    origin = info.origin.position
    # The whole rotation: a LiDAR may be mounted turned, or upside down.
    dx = (1 - 2 * (q.y * q.y + q.z * q.z)) * px + 2 * (q.x * q.y - q.w * q.z) * py
    dy = 2 * (q.x * q.y + q.w * q.z) * px + (1 - 2 * (q.x * q.x + q.z * q.z)) * py
    dx, dy = dx + t.x - origin.x, dy + t.y - origin.y
    yaw = yaw_of(info.origin.orientation)
    column = np.floor((np.cos(yaw) * dx + np.sin(yaw) * dy) / info.resolution).astype(int)
    row = np.floor((np.cos(yaw) * dy - np.sin(yaw) * dx) / info.resolution).astype(int)
    inside = (column >= 0) & (column < info.width) & (row >= 0) & (row < info.height)
    return float(near_walls[row[inside], column[inside]].sum()) / px.size


class Tracker:
    """Turn the fit of each scan into a verdict that does not flicker."""

    def __init__(self, good=0.6, bad=0.35):
        """Start without a verdict."""
        self.good, self.bad = good, bad
        self.state = self._next = 'localizing'
        self._since = 0.0

    def __call__(self, fit, now):
        """Take the fit of one scan at a time in seconds; return the verdict."""
        seen = 'localized' if fit >= self.good else 'lost' if fit < self.bad else 'localizing'
        if seen != self._next:
            self._next, self._since = seen, now
        if now - self._since >= HOLD[seen]:
            self.state = seen
        return self.state


class LocalizationMonitorNode(Node):
    """Publishes /localization_state."""

    def __init__(self):
        """Publish the state, and watch for a localiser."""
        super().__init__('localization_monitor_node')
        self.declare_parameter('map_frame', 'map')
        # Not tried against real walls yet: tune them there.
        self.declare_parameter('localized_fit', 0.6)
        self.declare_parameter('lost_fit', 0.35)
        self._publisher = self.create_publisher(String, 'localization_state', LATCHED)
        self._state = None
        self._subscriptions_while_localizing = []
        self._listener = None
        self.create_timer(1.0, self._check)
        self._check()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _report(self, state):
        if state != self._state:
            self._state = state
            self._publisher.publish(String(data=state))
            self.get_logger().info(f'Localization state: {state}')

    def _check(self):
        """Follow the localiser coming and going, and drop a verdict that scans stopped feeding."""
        localizing = self.count_subscribers('initialpose') > 0
        if localizing != (self._listener is not None):
            self._start() if localizing else self._stop()
        if not localizing:
            self._report('mapping')
        elif self._now() - self._judged > SCAN_TIMEOUT:
            self._report('localizing')

    def _start(self):
        self._walls = self._info = None
        self._judged = 0.0
        self._tracker = Tracker(
            self.get_parameter('localized_fit').value, self.get_parameter('lost_fit').value)
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer, self, spin_thread=False)
        self._subscriptions_while_localizing = [
            self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED),
            self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data),
        ]
        self._report('localizing')

    def _stop(self):
        self._listener.unregister()
        self._listener = None
        for subscription in self._subscriptions_while_localizing:
            self.destroy_subscription(subscription)
        self._subscriptions_while_localizing = []

    def _on_map(self, grid):
        if self._walls is None:
            near = walls(grid)
            if near.any():
                self._walls, self._info = near, grid.info

    def _on_scan(self, scan):
        now = self._now()
        if self._walls is None or now - self._judged < SCAN_PERIOD:
            return
        try:
            transform = self._buffer.lookup_transform(
                self.get_parameter('map_frame').value, scan.header.frame_id, Time()).transform
        except tf2_ros.TransformException:
            return
        fit = scan_fit(self._walls, self._info, scan, transform)
        if fit is not None:
            self._judged = now
            self._report(self._tracker(fit, now))


def main(args=None):
    """Run the node until shutdown."""
    rclpy.init(args=args)
    node = LocalizationMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
