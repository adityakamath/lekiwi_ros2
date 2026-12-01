"""Derive Nav2 speed limits from the joystick configuration's axis magnitudes."""
import math

import yaml


def velocity_overrides(teleop_path, params_path=None):
    """Return per-node parameter overrides; reject missing or unsafe axis scales."""
    with open(teleop_path) as stream:
        config = yaml.safe_load(stream)
    axes = config['/**/joy_teleop']['ros__parameters']['teleop']['axis_mappings']
    limits = []
    for name in ('twist-linear-x', 'twist-linear-y', 'twist-angular-z'):
        scale = axes[name]['scale']
        if isinstance(scale, bool) or not isinstance(scale, (int, float)):
            raise ValueError(f'{name}.scale must be numeric')
        if not math.isfinite(scale) or scale == 0:
            raise ValueError(f'{name}.scale must be finite and nonzero')
        if axes[name].get('offset', 0.0) != 0:
            raise ValueError(f'{name}.offset must be zero for symmetric velocity limits')
        limits.append(abs(float(scale)))
    x, y, yaw = limits
    plugin_ids = ['FollowPath']
    spin = yaw
    if params_path is not None:
        with open(params_path) as stream:
            document = yaml.safe_load(stream)
        nav_params = document['/**/controller_server']['ros__parameters']
        # a spin that stops late overshoots by (speed x latency): the params file may cap the spin speed below the yaw limit
        cap = ((document.get('/**/behavior_server') or {}).get('ros__parameters') or {}).get('spin_max_rotational_vel')
        if isinstance(cap, (int, float)) and not isinstance(cap, bool) and math.isfinite(cap) and cap > 0:
            spin = min(yaw, float(cap))
        plugin_ids = [plugin_id for plugin_id in nav_params['controller_plugins']
                      if nav_params[plugin_id]['plugin'] == 'nav2_mppi_controller::MPPIController']
        if not plugin_ids:
            raise ValueError('params_file must configure an MPPI controller plugin')
    controller_limits = {}
    for plugin_id in plugin_ids:
        controller_limits.update({
            f'{plugin_id}.vx_max': x, f'{plugin_id}.vx_min': -x,
            f'{plugin_id}.vy_max': y, f'{plugin_id}.vy_min': -y,
            f'{plugin_id}.wz_max': yaw, f'{plugin_id}.wz_min': -yaw,
        })
    return {
        'controller_server': controller_limits,
        'behavior_server': {'max_rotational_vel': spin},
        'velocity_smoother': {'max_velocity': limits, 'min_velocity': [-v for v in limits]},
    }
