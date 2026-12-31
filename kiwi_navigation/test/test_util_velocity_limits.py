"""Pure-Python derivation tests; run directly without ROS with PyYAML installed."""

import ast
from pathlib import Path
import sys
import tempfile
import unittest

from test_navigation_config import velocity_overrides
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class TestVelocityLimits(unittest.TestCase):

    def derive(self, scales, offset=0):
        axes = {
            name: {'scale': scale, 'offset': offset}
            for name, scale in zip(('twist-linear-x', 'twist-linear-y', 'twist-angular-z'), scales)
        }
        config = {'/**/joy_teleop': {'ros__parameters': {'teleop': {'axis_mappings': axes}}}}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'teleop.yaml'
            path.write_text(yaml.safe_dump(config))
            return velocity_overrides(path)

    def test_changed_and_inverted_scales_propagate(self):
        for scales in ([0.3, 0.4, 1.2], [-0.12, 0.25, -0.9]):
            with self.subTest(scales=scales):
                result = self.derive(scales)
                limits = list(map(abs, scales))
                self.assertEqual(result['velocity_smoother']['max_velocity'], limits)
                self.assertEqual(result['velocity_smoother']['min_velocity'], [-v for v in limits])
                self.assertEqual(result['behavior_server']['max_rotational_vel'], limits[2])
                for axis, value in zip(('vx', 'vy', 'wz'), limits):
                    self.assertEqual(result['controller_server'][f'FollowPath.{axis}_max'], value)
                    self.assertEqual(result['controller_server'][f'FollowPath.{axis}_min'], -value)

    def test_a_spin_cap_in_the_params_file_lowers_the_spin_speed_only(self):
        with tempfile.TemporaryDirectory() as directory:
            teleop, params = Path(directory) / 'teleop.yaml', Path(directory) / 'nav2.yaml'
            axes = {
                name: {'scale': scale, 'offset': 0}
                for name, scale in zip(
                    ('twist-linear-x', 'twist-linear-y', 'twist-angular-z'), (0.2, 0.2, 0.8)
                )
            }
            teleop.write_text(
                yaml.safe_dump(
                    {'/**/joy_teleop': {'ros__parameters': {'teleop': {'axis_mappings': axes}}}}
                )
            )

            def derive(cap):
                behavior = (
                    {}
                    if cap is None
                    else {'/**/behavior_server': {'ros__parameters': {'max_rotational_vel': cap}}}
                )
                params.write_text(
                    yaml.safe_dump(
                        {
                            '/**/controller_server': {
                                'ros__parameters': {
                                    'controller_plugins': ['FollowPath'],
                                    'FollowPath': {
                                        'plugin': 'nav2_mppi_controller::MPPIController'
                                    },
                                }
                            },
                            **behavior,
                        }
                    )
                )
                return velocity_overrides(teleop, params)

            self.assertEqual(derive(0.4)['behavior_server']['max_rotational_vel'], 0.4)
            self.assertEqual(
                derive(2.0)['behavior_server']['max_rotational_vel'], 0.8
            )  # never above the teleop limit
            self.assertEqual(derive(None)['behavior_server']['max_rotational_vel'], 0.8)
            self.assertEqual(
                derive(0)['behavior_server']['max_rotational_vel'], 0.8
            )  # a non-positive cap is ignored
            self.assertEqual(
                derive(0.4)['controller_server']['FollowPath.wz_max'], 0.8
            )  # navigation keeps the full yaw rate

    def test_custom_mppi_plugin_id_receives_limits(self):
        with tempfile.TemporaryDirectory() as directory:
            teleop = Path(directory) / 'teleop.yaml'
            params = Path(directory) / 'nav2.yaml'
            axes = {
                name: {'scale': scale, 'offset': 0}
                for name, scale in zip(
                    ('twist-linear-x', 'twist-linear-y', 'twist-angular-z'), (0.3, 0.4, 0.8)
                )
            }
            teleop.write_text(
                yaml.safe_dump(
                    {'/**/joy_teleop': {'ros__parameters': {'teleop': {'axis_mappings': axes}}}}
                )
            )
            params.write_text(
                yaml.safe_dump(
                    {
                        '/**/controller_server': {
                            'ros__parameters': {
                                'controller_plugins': ['MyController'],
                                'MyController': {'plugin': 'nav2_mppi_controller::MPPIController'},
                            }
                        }
                    }
                )
            )
            limits = velocity_overrides(teleop, params)['controller_server']
        self.assertEqual(limits['MyController.vx_max'], 0.3)
        self.assertEqual(limits['MyController.vy_min'], -0.4)
        self.assertEqual(limits['MyController.wz_max'], 0.8)
        self.assertNotIn('FollowPath.vx_max', limits)

    def test_invalid_scales_and_offset_fail(self):
        for value in (0, float('nan'), float('inf'), True, 'fast'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.derive([0.2, value, 0.8])
        with self.assertRaises(ValueError):
            self.derive([0.2, 0.2, 0.8], offset=0.1)

    def test_launch_applies_overrides_after_yaml(self):
        path = Path(__file__).resolve().parents[1] / 'launch/nav2.launch.py'
        tree = ast.parse(path.read_text())
        overridden = set()
        for node in ast.walk(tree):
            if not isinstance(node, ast.List) or len(node.elts) < 2:
                continue
            first, second = node.elts[:2]
            if (
                isinstance(first, ast.Starred)
                and isinstance(first.value, ast.Name)
                and first.value.id == 'base_params'
                and isinstance(second, ast.Subscript)
                and isinstance(second.value, ast.Name)
                and second.value.id == 'speed_limits'
            ):
                overridden.add(ast.literal_eval(second.slice))
        self.assertEqual(overridden, {'controller_server', 'behavior_server', 'velocity_smoother'})
