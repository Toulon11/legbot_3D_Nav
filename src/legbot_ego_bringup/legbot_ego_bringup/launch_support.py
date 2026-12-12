"""Independent launch profiles; never rewrite EGO's source or native YAML."""
import math
import os
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

NATIVE_KEYS = ('max_vel', 'max_acc', 'max_vy', 'max_yaw_rate', 'planning_horizon', 'trajectory_speed_timing', 'collision_clearance',
               'body_aware_collision', 'preferred_clearance','retain_observed_obstacles','sensor_origin_topic',
               'map_size_x', 'map_size_y', 'map_size_z', 'robot_clearance_x',
               'robot_clearance_y', 'robot_clearance_z', 'frame_id', 'odom_topic',
               'cloud_topic', 'reference_topic', 'goal_topic', 'goal_use_message_z',
               'odom_timeout', 'require_ready')
DEMO_KEYS = ('world', 'x', 'y', 'z', 'yaw', 'control_start_delay', 'gazebo_gui', 'rviz')


def config_path():
    return os.path.join(share('legbot_ego_bringup'), 'config', 'native.yaml')


def declarations(keys):
    return [DeclareLaunchArgument(k, default_value='', description='Empty: read native config file')
            for k in keys]


def values(context, section, keys):
    with open(LaunchConfiguration('config_file').perform(context)) as f:
        cfg = yaml.safe_load(f)[section]
    result = {}
    for k in keys:
        override = LaunchConfiguration(k).perform(context)
        value = override if override else (cfg.get(k, False) if k == 'trajectory_speed_timing' else cfg[k])
        result[k] = str(value).lower() if isinstance(value, bool) else str(value)
    return result


def validate_native(cfg):
    for key in ('max_vel', 'max_acc', 'max_vy', 'max_yaw_rate', 'planning_horizon', 'collision_clearance',
                'map_size_x', 'map_size_y', 'map_size_z', 'robot_clearance_x',
                'robot_clearance_y', 'robot_clearance_z', 'odom_timeout', 'preferred_clearance'):
        if not math.isfinite(float(cfg[key])) or float(cfg[key]) <= 0:
            raise ValueError(key + ' must be finite and positive')
    for key in ('goal_use_message_z', 'require_ready', 'body_aware_collision','retain_observed_obstacles','trajectory_speed_timing'):
        if cfg[key] not in ('true', 'false'):
            raise ValueError(key + ' must be true or false')
