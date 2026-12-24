#!/usr/bin/env python3
"""Run /save_map and the node's waits against a fake slam_toolbox, on one thread."""

import os
import threading

from geometry_msgs.msg import TransformStamped
from lekiwi_navigation.map_saver_node import MapSaverNode
from PIL import Image
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.task import Future
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster
import yaml

# rclpy is initialized by conftest.py (session-scoped, idempotent).


def _fake_slam(prefix):
    """Return a node that writes the files slam_toolbox writes, and publishes the pose."""
    node = rclpy.create_node('fake_slam_toolbox')

    def save_map(request, response):
        name = request.name.data
        Image.new('L', (4, 4), 255).save(f'{name}.pgm')
        with open(f'{name}.yaml', 'w') as f:
            yaml.dump({'image': 'map.pgm', 'resolution': 0.05, 'origin': [0, 0, 0]}, f)
        response.result = 0
        return response

    def serialize(request, response):
        for ext in ('.posegraph', '.data'):
            with open(f'{request.filename}{ext}', 'w') as f:
                f.write('graph')
        response.result = 0
        return response

    node.create_service(SaveMap, 'slam_toolbox/save_map', save_map)
    node.create_service(SerializePoseGraph, 'slam_toolbox/serialize_map', serialize)
    pose = TransformStamped()
    pose.header.frame_id, pose.child_frame_id = f'{prefix}map', f'{prefix}base_footprint'
    pose.transform.translation.x, pose.transform.translation.y = 1.0, 2.0
    node.broadcaster = StaticTransformBroadcaster(node)
    node.broadcaster.sendTransform(pose)
    return node


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_save_map_finishes_on_one_thread(tmp_path, prefix):
    node = MapSaverNode()
    node._maps_dir = str(tmp_path)
    node.set_parameters([
        Parameter('map_frame', value=f'{prefix}map'),
        Parameter('base_frame', value=f'{prefix}base_footprint'),
    ])
    node.swap._folder = ''  # nothing loaded at launch
    slam = _fake_slam(prefix)
    client = slam.create_client(SetBool, 'save_map')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(slam)
    threads = threading.active_count()
    try:
        assert client.wait_for_service(timeout_sec=10.0)
        for expected in ('New map saved', 'Current map overwritten'):
            future = client.call_async(SetBool.Request(data=True))
            executor.spin_until_future_complete(future, timeout_sec=20.0)
            assert future.done() and future.result().message == expected
        folder = node.swap._folder
        # Both saves fall within one second: the second must not have used the first's folder.
        assert os.path.isfile(os.path.join(folder, 'map.pgm'))
        assert os.path.isdir(os.path.join(folder, 'previous'))
        with open(os.path.join(folder, 'starting_pose.yaml')) as f:
            assert yaml.safe_load(f) == {'x': 1.0, 'y': 2.0, 'theta': 0.0}
        assert threading.active_count() == threads
    finally:
        executor.shutdown()
        node.destroy_node()
        slam.destroy_node()


def test_wait_gives_up_after_its_timeout():
    node = MapSaverNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        task = executor.create_task(node.wait(Future(executor=executor), 0.2))
        executor.spin_until_future_complete(task, timeout_sec=10.0)
        assert task.done() and task.result() is False
    finally:
        executor.shutdown()
        node.destroy_node()
