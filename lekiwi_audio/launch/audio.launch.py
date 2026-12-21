#!/usr/bin/env python3
"""Launch the LeKiwi audio indicator node."""

from launch import LaunchDescription
from launch_ros.actions import Node
from lekiwi_control.service_events import public_service_events


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='lekiwi_audio',
                executable='indicator_node',
                name='indicator_node',
                output='log',
                respawn=True,
                # It reads the events of every service on their visible names.
                remappings=public_service_events(),
            ),
        ]
    )
