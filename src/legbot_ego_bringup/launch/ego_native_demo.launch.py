"""One independent Gazebo + native EGO experiment, without exploration tasks."""
import math
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from legbot_ego_bringup.launch_support import (
    config_path, declarations, values, validate_native, NATIVE_KEYS, DEMO_KEYS)


def include(package, filename, arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        share(package), 'launch', filename)), launch_arguments=arguments.items())


def setup(context):
    native = values(context, 'native', NATIVE_KEYS)
    demo = values(context, 'demo', DEMO_KEYS)
    validate_native(native)
    # The bundled truth adapter publishes these exact global interfaces.
    if native['frame_id'] != 'map' or native['odom_topic'] != '/slam/global_odometry_base' or native[
            'cloud_topic'] != '/slam/global_cloud_registered' or native['require_ready'] != 'true':
        raise ValueError('demo requires the map/global truth topics and require_ready=true; '
                         'use ego_native.launch.py for an existing localization stack')
    delay = float(demo['control_start_delay'])
    if not math.isfinite(delay) or delay < 0:
        raise ValueError('control_start_delay must be finite and nonnegative')
    world = demo['world']
    if not os.path.isabs(world):
        world = os.path.join(share('legbot_bringup'), 'worlds', world)
    if not os.path.isfile(world):
        raise ValueError('world does not exist: ' + world)
    sequencer = Node(package='legbot_bringup', executable='go2_demo_sequencer',
        name='go2_demo_sequencer', output='screen', parameters=[
            os.path.join(share('legbot_bringup'), 'config', 'go2_execution.yaml'),
            {'use_sim_time': True, 'odom_topic': native['odom_topic'],
             'cloud_topic': native['cloud_topic'], 'localization_label': 'EGO native / Gazebo truth'}],
        remappings=[('/scan/planning/bspline', '/ego/startup/bspline'),
                    ('/scan/plan_ready', '/ego/startup/plan_ready'),
                    ('/exploration/task_active', '/ego/startup/task_active')])
    actions = [include('legbot_bringup', 'simulation.launch.py', {
        'gui': demo['gazebo_gui'], 'world': world,
        **{k: demo[k] for k in ('x', 'y', 'z', 'yaw')},
        'navigation_source': 'ground_truth', 'navigation_interface': 'global',
        'publish_ground_truth': 'true',
        'command_max_vx': native['max_vel'], 'command_max_vy': native['max_vy'],
        'command_max_yaw_rate': native['max_yaw_rate']}),
        include('legbot_ego_bringup', 'ego_native.launch.py', {
            **native, 'use_sim_time': 'true',
            'config_file': LaunchConfiguration(
                'config_file').perform(context)}),
        TimerAction(period=delay, actions=[sequencer])]
    if demo['rviz'] == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(share('legbot_ego_bringup'), 'rviz', 'native.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config_file', default_value=config_path()),
        *declarations(NATIVE_KEYS), *declarations(DEMO_KEYS), OpaqueFunction(function=setup)])
