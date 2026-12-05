"""Use the compact Building world with the normal online exploration stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    exploration = get_package_share_directory('legbot_exploration')
    bringup = get_package_share_directory('legbot_bringup')
    world = os.path.join(bringup, 'worlds', 'BuildingCrossLayerTest.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('local_backend', default_value='scan', choices=['scan','ego']),
        DeclareLaunchArgument('record_metrics',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('x',default_value='-6.75'),
        DeclareLaunchArgument('y',default_value='9.60'),
        DeclareLaunchArgument('z',default_value='0.50'),
        DeclareLaunchArgument('yaw',default_value='-1.5707963'),
        DeclareLaunchArgument('result_directory',default_value=''),
        DeclareLaunchArgument('metrics_floors',default_value='[{"name":"floor_1","height":0.0},{"name":"floor_2","height":1.46},{"name":"floor_3","height":2.96},{"name":"floor_4","height":4.43}]'),
        DeclareLaunchArgument('metrics_target_floor',default_value='floor_4'),
        DeclareLaunchArgument('metrics_spawn_ground',default_value='[-6.75,9.60,0.0]'),
        DeclareLaunchArgument('mission_return_home',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('metrics_method',default_value='legbot_online_pct'),
        DeclareLaunchArgument('metrics_protocol_file',default_value=''),
        DeclareLaunchArgument('metrics_trial_id',default_value='1'),
        DeclareLaunchArgument('metrics_resolution',default_value='0.1'),
        DeclareLaunchArgument('metrics_height_tolerance',default_value='0.05'),
        DeclareLaunchArgument('metrics_robot_reference_height',default_value=''),
        DeclareLaunchArgument('robot_reference_height',default_value=''),
        DeclareLaunchArgument('robot_radius',default_value=''),
        DeclareLaunchArgument('ego_max_vel',default_value='',description='Empty: use EGO native.yaml only'),
        DeclareLaunchArgument('ego_max_acc',default_value=''),
        DeclareLaunchArgument('ego_max_vy',default_value=''),
        DeclareLaunchArgument('ego_max_yaw_rate',default_value=''),
        DeclareLaunchArgument('scan_max_vel',default_value='',description='Empty: use the underlying YAML configuration'),
        DeclareLaunchArgument('scan_max_vy',default_value=''),
        DeclareLaunchArgument('scan_max_yaw_rate',default_value=''),
        DeclareLaunchArgument('scan_max_acc',default_value='',description='Empty: use the underlying YAML configuration'),
        DeclareLaunchArgument('scan_map_resolution',default_value='',description='Empty: use SCAN YAML; independent of PCT resolution'),
        DeclareLaunchArgument('scan_execution_profile',default_value='legacy',choices=['legacy','online']),
        DeclareLaunchArgument('pct_compare_wait_budget',default_value=''),
        DeclareLaunchArgument('mapping_resolution',default_value='',description='Empty: use the underlying YAML configuration'),
        DeclareLaunchArgument('mapping_terrain_kernel',default_value='',description='Empty: use the underlying YAML configuration'),
        DeclareLaunchArgument('mapping_inflation_kernel',default_value='',description='Empty: use the underlying YAML configuration'),
        DeclareLaunchArgument('metrics_max_sim_seconds',default_value='0.0'),
        DeclareLaunchArgument('metrics_capture_wall_seconds',default_value='0.0'),
        DeclareLaunchArgument('metrics_partial_run',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('world', default_value=world, description='Compact Building test world'),
        DeclareLaunchArgument('skip_start_floor_exploration', default_value='', choices=['', 'true', 'false'],
                              description='Skip initial-floor ordinary tasks and select ascending frontiers or measured supports. Empty uses exploration.yaml.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                exploration, 'launch', 'multi_layer_exploration_demo.launch.py')),
            launch_arguments={
                **{k:LaunchConfiguration(k) for k in ('ego_max_vel','ego_max_acc','ego_max_vy','ego_max_yaw_rate','local_backend','mapping_resolution','mapping_terrain_kernel','mapping_inflation_kernel','pct_compare_wait_budget','scan_execution_profile','scan_map_resolution')},
                **{k:LaunchConfiguration(k) for k in ('metrics_robot_reference_height','robot_reference_height','robot_radius')},
                **{name:LaunchConfiguration(name) for name in ('metrics_protocol_file', 'metrics_trial_id', 'metrics_resolution', 'metrics_height_tolerance', 'scan_max_vel', 'scan_max_vy', 'scan_max_yaw_rate', 'scan_max_acc')},
                'record_metrics':LaunchConfiguration('record_metrics'),
                'result_directory':LaunchConfiguration('result_directory'),
                **{name:LaunchConfiguration(name) for name in ('metrics_method','metrics_max_sim_seconds',
                    'metrics_capture_wall_seconds','metrics_partial_run')},
                'metrics_floors':LaunchConfiguration('metrics_floors'),
                'metrics_target_floor':LaunchConfiguration('metrics_target_floor'),
                'metrics_single_floor':'',
                'mission_return_home':LaunchConfiguration('mission_return_home'),
                'metrics_spawn_ground':LaunchConfiguration('metrics_spawn_ground'),
                'world': LaunchConfiguration('world'),
                **{k:LaunchConfiguration(k) for k in ('x','y','z','yaw')},
                'skip_start_floor_exploration': LaunchConfiguration('skip_start_floor_exploration'),
                # Start on open ground with the first flight in front of GO2.
            }.items()),
    ])
