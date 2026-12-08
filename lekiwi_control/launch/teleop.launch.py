#!/usr/bin/env python3
"""
Launch LeKiwi's joystick teleop stack: joy_teleop (+ joy_node when running locally).

Included
unconditionally from control.launch.py - only joy_node is gated by the 'joy' argument, false by
default when /joy is published remotely instead.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    """Build joy_teleop (+ joy_node when 'joy' is true) for the base."""
    use_sim_time = IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)
    launch_joy = IfCondition(LaunchConfiguration('joy')).evaluate(context)

    pkg_ctrl = FindPackageShare('lekiwi_control').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)

    teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        parameters=[
            f'{pkg_ctrl}/config/base_teleop.yaml',
            {'use_sim_time': use_sim_time},
            {'teleop.axis_mappings.header-frame_id.value': f'{prefix}base_link'},
        ],
        output='screen',
    )

    actions = [teleop_node]

    if launch_joy:
        actions.append(
            Node(
                package='joy',
                executable='joy_node',
                name='joy_node',
                output='log',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    return actions


def generate_launch_description():
    """Declare teleop launch arguments and launch via launch_setup."""
    declared_arguments = [
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='',
            description='TF frame prefix, e.g. robot1/; set by lekiwi.launch.py.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator instead of system time.',
        ),
        DeclareLaunchArgument(
            'joy',
            default_value='false',
            description='Launch joy_node on this device. Set true when the joystick is '
            'connected locally; '
            'leave false when /joy is published from a remote device.',
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
