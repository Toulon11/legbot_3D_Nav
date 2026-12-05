"""Resolve limits from the selected backend only, before launching any nodes."""
import math
import yaml


SPEED_KEYS = ('max_vel', 'max_acc', 'max_vy', 'max_yaw_rate')


def load_speed_limits(backend, overrides, config_path):
    with open(config_path) as stream:
        config = yaml.safe_load(stream)
    if backend == 'scan':
        planner = config['scan_planner_node']['ros__parameters']
        control = config['scan_go2_cmd_adapter']['ros__parameters']
        defaults = dict(max_vel=planner['manager.max_vel'], max_acc=planner['manager.max_acc'],
                        max_vy=control['max_vy'], max_yaw_rate=control['max_vyaw'])
    elif backend == 'ego':
        defaults = config['native']
    else:
        raise ValueError('unknown local backend: ' + backend)
    limits = {}
    for key in SPEED_KEYS:
        argument = backend + '_' + key
        value = overrides.get(argument, '') or defaults[key]
        if not math.isfinite(float(value)) or float(value) <= 0:
            raise ValueError('invalid ' + argument)
        limits[key] = str(value)
    return limits
