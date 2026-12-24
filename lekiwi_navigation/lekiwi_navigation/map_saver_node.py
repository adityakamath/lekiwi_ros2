#!/usr/bin/env python3
"""
map_saver_node — save the slam_toolbox map on request.

One std_srvs/srv/SetBool service, usable from joy_teleop button bindings or Foxglove's
"Call Service" panel:

  /save_map
      true  - save the map (slam_toolbox save_map + serialize_map) over the current map, or into
              a new timestamped directory under maps/ if there is none, plus the robot's current
              map-frame pose for localization startup, plus a filters/ subdirectory containing
              placeholder keepout/speed masks sized to match the saved map.
              Rejected while another map operation runs.
      false - no-op

/localization, /clear_map and /map_status are described in slam_swap.py, which also handles
the /save_map calls.

Parameters
----------
    save_timeout  float  Seconds to wait for slam_toolbox to answer a save (default: 15.0)

The node runs on one thread. Its service handlers are coroutines: they wait for other services
with wait(), sleep() and call(), which hand the thread back to the executor.

"""

from datetime import datetime
import math
import os
import signal
import time

from lekiwi_navigation.slam_swap import SlamSwap
from PIL import Image
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_services_default
from rclpy.service_introspection import ServiceIntrospectionState
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rclpy.time import Time
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_srvs.srv import SetBool
import tf2_ros
import yaml


class MapSaverNode(Node):
    """Saves the slam_toolbox map and starting pose on request."""

    def __init__(self):
        """Resolve the maps directory and create the /save_map service."""
        super().__init__('map_saver_node')

        # realpath resolves the --symlink-install symlink, so this always points to the
        # source tree (src/lekiwi_ros2/lekiwi_navigation/maps/), not the install directory.
        _src_pkg = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        self._maps_dir = os.path.join(_src_pkg, 'maps')
        os.makedirs(self._maps_dir, exist_ok=True)

        self.declare_parameter('save_timeout', 15.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self._save_timeout = self.get_parameter('save_timeout').value

        # One thread: a handler that waits must not block its group, so the group is reentrant.
        self.group = ReentrantCallbackGroup()
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._save_client = self.create_client(
            SaveMap, 'slam_toolbox/save_map', callback_group=self.group
        )
        self._serialize_client = self.create_client(
            SerializePoseGraph, 'slam_toolbox/serialize_map', callback_group=self.group
        )

        self.swap = SlamSwap(self)
        # Introspection lets a listener (e.g. the audio indicator node) observe every
        # call's request+response on /save_map/_service_event, regardless of caller.
        save_srv = self.create_service(
            SetBool, 'save_map', self.swap.handle_save, callback_group=self.group
        )
        save_srv.configure_introspection(
            self.get_clock(), qos_profile_services_default, ServiceIntrospectionState.CONTENTS
        )
        self.get_logger().info(f'map_saver_node ready: /save_map -> {self._maps_dir!r}')

    async def wait(self, future, timeout):
        """Wait for a future without blocking the executor; return False on timeout."""
        woken = Future(executor=self.executor)

        def wake(*_):
            if not woken.done():
                woken.set_result(None)

        timer = self.create_timer(timeout, wake, callback_group=self.group, clock=self._steady)
        future.add_done_callback(wake)
        try:
            await woken
        finally:
            self.destroy_timer(timer)
        return future.done()

    async def sleep(self, seconds):
        """Sleep while the executor serves other callbacks."""
        await self.wait(Future(executor=self.executor), seconds)

    async def call(self, client, request, timeout=None):
        """Call a service and return its reply; raise if it is absent or silent."""
        deadline = time.monotonic() + 10.0
        while not client.service_is_ready():
            if time.monotonic() > deadline:
                raise RuntimeError(f'{client.srv_name} is not available')
            await self.sleep(0.2)
        future = client.call_async(request)
        if not await self.wait(future, timeout or self._save_timeout):
            client.remove_pending_request(future)
            raise RuntimeError(f'{client.srv_name} did not answer')
        return future.result()

    async def pose(self, timeout=2.0):
        """Return (x, y, yaw) of the robot in the map."""
        frames = (
            self.get_parameter('map_frame').value, self.get_parameter('base_frame').value
        )
        # Listen only while asked: a permanent listener decodes every /tf message.
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer, self, spin_thread=False)
        try:
            deadline = time.monotonic() + timeout
            while not buffer.can_transform(*frames, Time()) and time.monotonic() < deadline:
                await self.sleep(0.05)
            tf = buffer.lookup_transform(*frames, Time()).transform
        finally:
            listener.unregister()
        q = tf.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tf.translation.x, tf.translation.y, yaw

    def _new_folder(self):
        """Create a folder that did not exist: a save must never write into another map."""
        stem = os.path.join(self._maps_dir, datetime.now().strftime('%Y_%m_%d_%H_%M_%S'))
        folder, number = stem, 1
        while os.path.exists(folder):
            number += 1
            folder = f'{stem}_{number}'
        os.makedirs(folder)
        return folder

    async def save(self):
        """Write map, filter masks, pose graph and starting pose into a new folder; return it."""
        folder = self._new_folder()
        name = os.path.join(folder, 'map')
        self.get_logger().info(f'Saving map to {name!r}')
        request = SaveMap.Request()
        request.name.data = name
        if (await self.call(self._save_client, request)).result != 0:
            raise RuntimeError('slam_toolbox did not save the map')
        self._create_placeholder_filters(name)
        request = SerializePoseGraph.Request(filename=name)
        if (await self.call(self._serialize_client, request)).result != 0:
            raise RuntimeError('slam_toolbox did not save the pose graph')
        await self._save_starting_pose(folder)
        return folder

    def _create_placeholder_filters(self, map_name):
        """Create filters/ with no-op keepout/speed masks sized to match the saved map."""
        save_dir = os.path.dirname(map_name)
        filters_dir = os.path.join(save_dir, 'filters')
        try:
            os.makedirs(filters_dir, exist_ok=True)
            with open(f'{map_name}.yaml') as f:
                map_yaml = yaml.safe_load(f)
            width, height = Image.open(f'{map_name}.pgm').size

            mask = Image.new('L', (width, height), 255)
            mask_configs = {
                'keepout_mask': {'mode': 'trinary', 'occupied_thresh': 0.65, 'free_thresh': 0.196},
                'speed_mask': {'mode': 'scale', 'occupied_thresh': 1.0, 'free_thresh': 0.0},
            }
            for name, mode_params in mask_configs.items():
                mask.save(os.path.join(filters_dir, f'{name}.pgm'))
                with open(os.path.join(filters_dir, f'{name}.yaml'), 'w') as f:
                    yaml.dump(
                        {
                            'image': f'{name}.pgm',
                            'resolution': map_yaml['resolution'],
                            'origin': map_yaml['origin'],
                            'negate': 0,
                            **mode_params,
                        },
                        f,
                    )
            self.get_logger().info(f'Placeholder filter masks created: {filters_dir}')
        except Exception as e:
            self.get_logger().warning(
                f'Could not create placeholder filter masks - no-go/speed zones will be '
                f'unavailable for this map until masks exist: {e}'
            )

    async def _save_starting_pose(self, folder):
        """Write starting_pose.yaml next to the map files."""
        try:
            x, y, theta = await self.pose()
            with open(os.path.join(folder, 'starting_pose.yaml'), 'w') as f:
                yaml.dump({'x': float(x), 'y': float(y), 'theta': float(theta)}, f)
            self.get_logger().info(f'Starting pose saved: x={x:.3f} y={y:.3f} theta={theta:.3f}')
        except Exception as e:
            self.get_logger().warning(
                f'Could not save starting pose (localization will start at map origin): {e}'
            )


def main(args=None):
    """
    Initialize ROS, spin the support nodes and shut down cleanly.

    Initialize rclpy, spin MapSaverNode, and shut down cleanly.
    """
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is
    # destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MapSaverNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        node.swap.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
