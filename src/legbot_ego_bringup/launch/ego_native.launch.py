"""EGO map/planner with shared body geometry; native tracking plus serial tasks."""
import os
import math
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, EmitEvent, LogInfo)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from legbot_ego_bringup.launch_support import (
    config_path, declarations, values, validate_native, NATIVE_KEYS)


def setup(context):
    cfg = values(context, 'native', NATIVE_KEYS)
    tasks = LaunchConfiguration('tasks').perform(context) == 'true'
    validate_native(cfg)
    native = {k: cfg[k] for k in NATIVE_KEYS if k not in (
        'reference_topic', 'goal_topic', 'goal_use_message_z', 'odom_timeout', 'require_ready',
        'max_vy', 'max_yaw_rate')}
    native.update(use_sim_time=LaunchConfiguration('use_sim_time').perform(context),
                  standalone_preprocess_reference=LaunchConfiguration('standalone_preprocess_reference').perform(context),
                  global_path_topic='/ego/native_reference_path',
                  bspline_topic='/ego/planning/bspline', cmd_vel_topic=('/ego/native_cmd_vel' if tasks else '/cmd_vel'),
                  task_interface=str(tasks).lower(),
                  occupancy_topic='/ego/grid_map/occupancy',
                  occupancy_inflate_topic='/ego/grid_map/occupancy_inflate',
                  optimal_path_topic='/ego/optimal_list', goal_topic='/ego/goal_point')
    inputs = Node(package='legbot_ego_bringup', executable='ego_native_inputs', output='screen',
                  parameters=[{**{k: cfg[k] for k in ('frame_id', 'odom_topic', 'reference_topic', 'goal_topic')},
                               **{k: cfg[k] == 'true' for k in ('goal_use_message_z', 'require_ready')},
                               'odom_timeout': float(cfg['odom_timeout']),
                               'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])
    if tasks:
        with open(LaunchConfiguration('config_file').perform(context)) as stream:
            gateway_parameters = yaml.safe_load(stream).get('gateway', {})
        with open(os.path.join(share('legbot_bringup'),'config','ego.yaml')) as stream:
            map_parameters=yaml.safe_load(stream)['ego_planner_node']['ros__parameters']
        resolution=float(map_parameters['grid_map.resolution'])
        with open(os.path.join(share('legbot_bringup'),'config','robot_geometry.yaml')) as stream:
            geometry=yaml.safe_load(stream)['/**']['ros__parameters']
        support=LaunchConfiguration('support_cloud_topic').perform(context)
        if support!='default':gateway_parameters['support_cloud_topic']=support
        gateway_parameters.update(map_resolution=resolution,
            native_inflation=math.ceil(float(map_parameters['grid_map.obstacles_inflation'])/resolution)*resolution,
            native_vertical_inflation=resolution,recovery_body_radius=float(geometry['robot_radius']),
            recovery_margin=float(geometry['waypoint_safety_margin']),
            robot_reference_height=float(geometry['robot_reference_height']))
        inputs = Node(package='legbot_ego_bringup', executable='ego_task_gateway', output='screen',
            parameters=[{**gateway_parameters, 'frame_id': cfg['frame_id'], 'odom_topic': cfg['odom_topic'],
                         'cloud_topic': cfg['cloud_topic'],
                         'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])
    recovery=[]
    if tasks:
        recovery.append(Node(package='scan_planner',executable='local_recovery_owner',
            name='local_recovery_owner',output='screen',parameters=[
                os.path.join(share('legbot_bringup'),'config','local_recovery.yaml'),
                {'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool),
                 'frame_id':cfg['frame_id'],'backend':'ego'}]))
    return [*recovery,LogInfo(msg='EGO: own map + body-envelope collision/clearance + native traj_server; no SCAN executor.'),
            RegisterEventHandler(OnProcessExit(target_action=inputs, on_exit=[EmitEvent(
                event=Shutdown(reason='EGO input/sole-command-owner guard exited'))])),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                share('legbot_ego_bringup'), 'launch', 'ego.launch.py')), launch_arguments=native.items()),
            inputs]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('support_cloud_topic',default_value='default'),
        DeclareLaunchArgument('config_file', default_value=config_path()),
        DeclareLaunchArgument('tasks', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('standalone_preprocess_reference', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        *declarations(NATIVE_KEYS), OpaqueFunction(function=setup)])
