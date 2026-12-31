"""Start the control stack with STS mock hardware."""

from pathlib import Path
import tempfile
import time
import unittest

from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from sensor_msgs.msg import JointState
import yaml


@pytest.mark.launch_test
# The Jazzy branch supports standalone MuJoCo, but not the native ROS bridge.
@launch_testing.parametrize('hardware_type', ['mock'])
def generate_test_description(hardware_type):
    """Launch control with sensors, diagnostics and the joystick disabled."""
    profile = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.safe_dump(
        dict.fromkeys(
            [
                'lidar',
                'imu',
                'battery_monitor',
                'rpi5',
                'respeaker',
                'vl53l5cx',
                'gemini2',
                'shelf',
            ],
            False,
        ),
        profile,
    )
    profile.close()
    control = Path(__file__).resolve().parents[1] / 'launch/control.launch.py'
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(control)),
                launch_arguments={
                    'use_mock': 'true' if hardware_type == 'mock' else 'false',
                    'ros2_control_hardware_type': (
                        'real' if hardware_type == 'mock' else 'mujoco'
                    ),
                    'mujoco_headless': 'true',
                    'hardware_config': profile.name,
                    'joy': 'false',
                    'diagnostics': 'false',
                    'enable_camera': 'false',
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {'hardware_profile': profile.name}


class TestControl(unittest.TestCase):

    def test_controllers_activate_and_joint_states_arrive(self, proc_output):
        """Verify controller activation and wheel feedback through ROS services and topics."""
        # Query only after the last spawner is done, not alongside its calls to the same service.
        proc_output.assertWaitFor('Configured and activated base_controller', timeout=90.0)
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node('test_mock_base')
        messages = []
        subscription = node.create_subscription(JointState, 'joint_states', messages.append, 10)
        client = node.create_client(ListControllers, 'controller_manager/list_controllers')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=40.0))
            deadline = time.monotonic() + 40.0
            active = set()
            while time.monotonic() < deadline:
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
                if future.done() and future.result() is not None:
                    active = {c.name for c in future.result().controller if c.state == 'active'}
                if {'joint_state_broadcaster', 'base_controller'} <= active and messages:
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue({'joint_state_broadcaster', 'base_controller'} <= active, active)
            self.assertTrue(messages, 'No joint states were published')
            self.assertTrue(
                {'left_wheel_joint', 'back_wheel_joint', 'right_wheel_joint'}
                <= set(messages[-1].name)
            )
        finally:
            node.destroy_subscription(subscription)
            node.destroy_client(client)
            node.destroy_node()


@launch_testing.post_shutdown_test()
class TestCleanup(unittest.TestCase):

    def test_remove_temporary_profile(self, hardware_profile):
        """Remove the temporary hardware profile after all launch processes stop."""
        Path(hardware_profile).unlink(missing_ok=True)
