#!/usr/bin/env python3
"""
Tests for lekiwi_navigation config files and launch argument surface.

Config tests: validate YAML structure and required keys without starting any nodes.
Launch tests: validate argument declarations using `ros2 launch --show-arguments`.
"""

import importlib.util
import os
from pathlib import Path
import subprocess

import yaml

_spec = importlib.util.spec_from_file_location(
    'nav2_launch_config', Path(__file__).parents[1] / 'launch/nav2.launch.py'
)
_nav2_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_nav2_launch)
velocity_overrides = _nav2_launch.velocity_overrides

_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_CFG_NAV2 = os.path.join(_PKG_SRC, 'config', 'nav2')
_CFG_RL = os.path.join(_PKG_SRC, 'config', 'robot_localization')


def _load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def _show_arguments(package, launch_file):
    result = subprocess.run(
        ['ros2', 'launch', '--show-arguments', package, launch_file],
        capture_output=True,
        text=True,
        timeout=30,
    )
    return result.stdout + result.stderr


# ── nav2.yaml ────────────────────────────────────────────────────────────────


class TestNav2Yaml:

    def setup_method(self):
        self.cfg = _load(os.path.join(_CFG_NAV2, 'nav2.yaml'))

    def test_required_structure(self):
        for key in (
            'bt_navigator',
            'controller_server',
            'planner_server',
            'behavior_server',
            'velocity_smoother',
            'collision_monitor',
            'local_costmap',
            'global_costmap',
            'waypoint_follower',
        ):
            assert f'/**/{key}' in self.cfg, f"Missing top-level key '{key}' in nav2.yaml"
        freq = self.cfg['/**/controller_server']['ros__parameters']['controller_frequency']
        assert isinstance(freq, (int, float)) and freq > 0
        local = self.cfg['/**/local_costmap']['local_costmap']['ros__parameters']['robot_radius']
        global_ = self.cfg['/**/global_costmap']['global_costmap']['ros__parameters'][
            'robot_radius'
        ]
        assert local > 0 and global_ > 0

    def test_velocity_messages_are_stamped(self):
        # Jazzy's Nav2 defaults to Twist; the twist switch and base controller use TwistStamped.
        nodes = ('controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor')
        for node in nodes:
            params = self.cfg[f'/**/{node}']['ros__parameters']
            assert params['enable_stamped_cmd_vel'] is True, node

    def test_mppi_motion_model_is_omni(self):
        model = self.cfg['/**/controller_server']['ros__parameters']['FollowPath']['motion_model']
        assert model == 'Omni', "MPPI motion_model must be 'Omni' for holonomic drive"

    def test_velocity_limits_have_single_source(self):
        mppi = self.cfg['/**/controller_server']['ros__parameters']['FollowPath']
        smoother = self.cfg['/**/velocity_smoother']['ros__parameters']
        assert not {'vx_max', 'vx_min', 'vy_max', 'vy_min', 'wz_max', 'wz_min'} & mppi.keys()
        assert not {'max_velocity', 'min_velocity'} & smoother.keys()
        assert (
            'max_rotational_vel' in self.cfg['/**/behavior_server']['ros__parameters']
        ), 'the spin speed is set here and capped by the teleop limit at launch'

    def test_collision_polygon_has_static_points_covering_the_robot(self):
        # Without static points the monitor cannot be configured again after a cleanup. One
        # polygon per direction, so an obstacle beside the robot cannot block a move away from it.
        poly = self.cfg['/**/collision_monitor']['ros__parameters']['FootprintApproach']
        local = self.cfg['/**/local_costmap']['local_costmap']['ros__parameters']
        radius = local['robot_radius']
        assert poly['type'] == 'velocity_polygon'
        sectors = {'forward', 'forward_left', 'left', 'backward_left',
                   'backward', 'backward_right', 'right', 'forward_right'}
        assert sectors <= set(poly['velocity_polygons'])
        for name in poly['velocity_polygons']:
            points = yaml.safe_load(poly[name]['points'])
            assert len(points) >= 3
            if name != 'stopped':  # tiny on purpose: rotation in place must stay possible
                assert max(max(abs(x), abs(y)) for x, y in points) >= radius

    def test_inflation_covers_the_circular_robot(self):
        # Nav2's circular collision checks use inflated center-cell costs. If the
        # inflation radius is smaller than the robot, obstacle cells outside that
        # radius can be traversed even though the robot body would overlap them.
        for name in ('local_costmap', 'global_costmap'):
            params = self.cfg[f'/**/{name}'][name]['ros__parameters']
            assert params['inflation_layer']['inflation_radius'] > params['robot_radius']

    def test_costmap_filters_default_disabled(self):
        """Filters must default to disabled; laser.launch.py enables them at runtime."""
        local_params = self.cfg['/**/local_costmap']['local_costmap']['ros__parameters']
        assert local_params['keepout_filter']['enabled'] is False
        assert local_params['speed_filter']['enabled'] is False


# ── slam_toolbox.yaml ─────────────────────────────────────────────────────────


def test_slam_toolbox_yaml():
    cfg = _load(os.path.join(_CFG_NAV2, 'slam_toolbox.yaml'))
    assert '/**/slam_toolbox' in cfg
    params = cfg['/**/slam_toolbox']['ros__parameters']
    for key in ('odom_frame', 'map_frame', 'base_frame', 'scan_topic'):
        assert key in params, f"Missing key '{key}' in slam_toolbox.yaml"
    assert params['odom_frame'] == 'odom'  # the Nav2 frame convention
    assert params['map_frame'] == 'map'
    assert params['base_frame'] == 'base_footprint'


# ── amcl.yaml ────────────────────────────────────────────────────────────────


def test_amcl_yaml():
    cfg = _load(os.path.join(_CFG_NAV2, 'amcl.yaml'))
    assert '/**/amcl' in cfg
    params = cfg['/**/amcl']['ros__parameters']
    # AMCL must use OmniMotionModel for the holonomic robot.
    assert 'Omni' in params['robot_model_type'], params['robot_model_type']
    assert params['max_particles'] > 0
    assert params['odom_frame_id'] == 'odom'
    assert params['base_frame_id'] == 'base_footprint'
    assert params['global_frame_id'] == 'map'


# ── EKF configs ──────────────────────────────────────────────────────────────


def test_every_ekf_config_has_the_common_settings():
    for name in ('ekf.yaml', 'ekf_imu.yaml', 'ekf_odom.yaml'):
        cfg = _load(os.path.join(_CFG_RL, name))
        assert '/**/ekf_node' in cfg, name
        params = cfg['/**/ekf_node']['ros__parameters']
        assert isinstance(params['frequency'], (int, float)) and params['frequency'] > 0, name
        assert isinstance(params['two_d_mode'], bool), name
        assert params['odom_frame'] == 'odom', name
        assert params['base_link_frame'] == 'base_footprint', name
        assert params['map_frame'] == 'map', name
        assert params['publish_tf'] is True, name


def test_ekf_fusion_sources_match_each_variant():
    base = _load(os.path.join(_CFG_RL, 'ekf.yaml'))['/**/ekf_node']['ros__parameters']
    imu_only = _load(os.path.join(_CFG_RL, 'ekf_imu.yaml'))['/**/ekf_node']['ros__parameters']
    odom_only = _load(os.path.join(_CFG_RL, 'ekf_odom.yaml'))['/**/ekf_node']['ros__parameters']
    assert 'odom0' in base, 'ekf.yaml must fuse wheel odom (odom0)'
    assert 'imu0' in base, 'ekf.yaml must fuse IMU (imu0)'
    # Wheel odom should contribute vx/vy but not absolute position: indices 0-2 are x/y/z
    # position (false), indices 6-7 are vx/vy (true).
    config = base['odom0_config']
    assert config[0] is False and config[1] is False, 'ekf.yaml odom0 should not fuse position'
    assert config[6] is True and config[7] is True, 'ekf.yaml odom0 must fuse vx and vy'
    assert 'odom0' not in imu_only, 'ekf_imu.yaml must not fuse wheel odometry (odom0)'
    assert 'imu0' in imu_only, 'ekf_imu.yaml must fuse IMU (imu0)'
    assert 'imu0' not in odom_only, 'ekf_odom.yaml must not fuse IMU (imu0)'
    assert 'odom0' in odom_only, 'ekf_odom.yaml must fuse wheel odometry (odom0)'


# ── Cross-file velocity limit consistency ─────────────────────────────────────


class TestCrossFileVelocityConsistency:
    """
    Check speed limits against the joystick axis scales.

    The base's speed limits are joy_teleop's axis scales
    (lekiwi_control/config/base_teleop.yaml); the controller enforces none, so launch derives
    Nav2 limits from them.

    Acceleration limits live in nav2.yaml only.
    """

    def setup_method(self):
        self.overrides = velocity_overrides(
            os.path.join(_PKG_SRC, '..', 'lekiwi_control', 'config', 'base_teleop.yaml')
        )
        # lekiwi_navigation lives at src/lekiwi_ros2/lekiwi_navigation;
        # lekiwi_control lives at src/lekiwi_ros2/lekiwi_control - same monorepo.
        teleop = _load(
            os.path.normpath(
                os.path.join(_PKG_SRC, '..', 'lekiwi_control', 'config', 'base_teleop.yaml')
            )
        )
        axes = teleop['/**/joy_teleop']['ros__parameters']['teleop']['axis_mappings']
        self.limits = [
            abs(axes[name]['scale'])
            for name in ('twist-linear-x', 'twist-linear-y', 'twist-angular-z')
        ]

    def test_behavior_server_rotation_limit_matches_teleop(self):
        bs = self.overrides['behavior_server']
        assert bs['max_rotational_vel'] == self.limits[2]

    def test_the_shipped_spin_cap_is_applied_and_never_exceeds_the_teleop_limit(self):
        with_cap = velocity_overrides(
            os.path.join(_PKG_SRC, '..', 'lekiwi_control', 'config', 'base_teleop.yaml'),
            os.path.join(_PKG_SRC, 'config', 'nav2', 'nav2.yaml'),
        )
        cap = _load(os.path.join(_PKG_SRC, 'config', 'nav2', 'nav2.yaml'))['/**/behavior_server'][
            'ros__parameters'
        ]['max_rotational_vel']
        assert 0 < cap <= self.limits[2]
        assert with_cap['behavior_server']['max_rotational_vel'] == cap

    def test_velocity_smoother_limits_match_teleop(self):
        vs = self.overrides['velocity_smoother']
        assert list(vs['max_velocity']) == self.limits
        assert list(vs['min_velocity']) == [-v for v in self.limits]


# ── map_saver.yaml, waypoint_recorder.yaml ────────────────────────────────────
# collision_toggle.yaml moved to lekiwi_control/config/ - its node now runs inside
# lekiwi_control's control_support_node, not here. See test_control_config.py.


def test_map_saver_yaml():
    cfg = _load(os.path.join(_CFG_NAV2, 'map_saver.yaml'))
    assert '/**/map_saver_node' in cfg
    t = cfg['/**/map_saver_node']['ros__parameters']['save_timeout']
    assert isinstance(t, (int, float)) and t > 0


def test_waypoint_recorder_yaml():
    cfg = _load(os.path.join(_CFG_NAV2, 'waypoint_recorder.yaml'))
    assert '/**/waypoint_recorder_node' in cfg
    params = cfg['/**/waypoint_recorder_node']['ros__parameters']
    for key in (
        'number_of_loops',
        'frame_id',
        'marker_topic',
        'diagnostics_topic',
        'max_retries',
    ):
        assert key in params, f"Missing key '{key}' in waypoint_recorder.yaml"
    assert params['frame_id'] == 'map'
    # Folded in from a dedicated /patrol_diagnostics topic so patrol status composes
    # with motor_diagnostics/bno055_diagnostics under one diagnostic_aggregator config.
    assert params['diagnostics_topic'] == 'diagnostics'
    assert isinstance(params['max_retries'], int) and params['max_retries'] > 0


# ── launch argument surface ──────────────────────────────────────────────────

_EXPECTED_ARGS = {
    'nav2.launch.py': [
        'params_file',
        'map_name',
        'use_sim_time',
        'autostart',
        'log_level',
        'diagnostics',
        'wp_loops',
    ],
    'navigation.launch.py': [
        'fusion_mode',
        'mission',
        'map_name',
        'use_sim_time',
        'diagnostics',
        'wp_loops',
    ],
    'slam.launch.py': ['mission', 'map_name', 'use_sim_time'],
    'ekf.launch.py': ['fusion_mode', 'use_sim_time'],
}


def test_expected_launch_args_declared():
    for launch_file, expected in _EXPECTED_ARGS.items():
        output = _show_arguments('lekiwi_navigation', launch_file)
        for arg in expected:
            assert arg in output, f"Expected argument '{arg}' not in {launch_file}"
