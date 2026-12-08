#!/usr/bin/env python3
"""
Run the control support nodes together in one process.

Combined process for lekiwi_control's non-real-time support nodes: bool_toggle_node,

twist_switch_node, collision_toggle_node. All three are lightweight, non-blocking, and
always launch together from control.launch.py - sharing one process/executor cuts DDS
participant count and per-process overhead for a group that has no reason to run as three
separate processes. collision_toggle_node's target (collision_monitor, in lekiwi_navigation)
doesn't need to exist for this process to run - it no-ops gracefully if it doesn't, see its
own _set_enabled.
"""

import signal

from lekiwi_control.bool_toggle_node import BoolToggleNode
from lekiwi_control.collision_toggle_node import CollisionToggleNode
from lekiwi_control.twist_switch_node import TeleopSwitchNode
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def main(args=None):
    """
    Initialize ROS, spin the support nodes and shut down cleanly.

    Initialize rclpy, spin all three nodes on one MultiThreadedExecutor, and shut down
    cleanly.
    """
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is
    # destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    toggle = BoolToggleNode()
    switch = TeleopSwitchNode()
    collision = CollisionToggleNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(toggle)
    executor.add_node(switch)
    executor.add_node(collision)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        executor.shutdown()
        collision.destroy_node()
        switch.destroy_node()
        toggle.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
