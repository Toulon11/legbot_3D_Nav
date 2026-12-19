"""Start exploration and the online multi-layer map with one Gazebo and one RViz."""

import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from legbot_exploration.rviz_display import layer_rviz_actions


def setup_rviz(context):
    if LaunchConfiguration('show_layer_rviz').perform(context)!='true':return []
    exploration=share('legbot_exploration')
    return layer_rviz_actions(os.path.join(exploration,'rviz','multi_layer_map.rviz'),
        os.path.join(exploration,'config','multi_layer_map.yaml'),
        LaunchConfiguration('mapping_resolution').perform(context))


def generate_launch_description():
    bringup = share('legbot_bringup')
    exploration = share('legbot_exploration')
    exploration_demo = os.path.join(exploration, 'launch', 'exploration_demo.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('sensor_profile_json',default_value=''),
        DeclareLaunchArgument('localization_max_range',default_value=''),
        DeclareLaunchArgument('fastlio_alignment_mode',default_value='gazebo_truth',choices=['gazebo_truth','spawn_pose']),
        DeclareLaunchArgument('local_backend', default_value='scan', choices=['scan','ego']),
        DeclareLaunchArgument('mission_return_home',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('mission_home',default_value=''),
        DeclareLaunchArgument('mission_target_height',default_value='4.43'),
        DeclareLaunchArgument('record_metrics',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('x',default_value='-27.0'),
        DeclareLaunchArgument('y',default_value='6.0'),
        DeclareLaunchArgument('z',default_value='0.50'),
        DeclareLaunchArgument('yaw',default_value='0.0'),
        DeclareLaunchArgument('result_directory',default_value=''),
        DeclareLaunchArgument('metrics_floors',default_value='[]'),
        DeclareLaunchArgument('metrics_target_floor',default_value=''),
        DeclareLaunchArgument('metrics_single_floor',default_value=''),
        DeclareLaunchArgument('metrics_reference_file',default_value=''),
        DeclareLaunchArgument('metrics_spawn_ground',default_value='[-27.0,6.0,0.0]'),
        DeclareLaunchArgument('metrics_max_sim_seconds',default_value='0.0'),
        DeclareLaunchArgument('metrics_capture_wall_seconds',default_value='0.0'),
        DeclareLaunchArgument('metrics_partial_run',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('metrics_method',default_value='legbot_online_pct'),
        DeclareLaunchArgument('metrics_voxel_reference_file',default_value=''),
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
        DeclareLaunchArgument(
            'world', default_value=os.path.join(bringup, 'worlds', 'Building.sdf'),
            description='Gazebo world used by the exploration demo.'),
        DeclareLaunchArgument('localization_source', default_value='gazebo',
                              choices=['gazebo', 'fastlio', 'fastlivo']),
        DeclareLaunchArgument('control_start_delay', default_value='12.0'),
        DeclareLaunchArgument('scan_robot_radius', default_value='0.35',
                              description='SCAN horizontal obstacle inflation radius in metres.'),
        DeclareLaunchArgument('show_layer_rviz', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('gazebo_gui', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('enable_ground_lidar', default_value='true', choices=['true', 'false'],
                              description='Start the downward LiDAR and fuse its registered cloud into the online PCT map.'),
        DeclareLaunchArgument('skip_start_floor_exploration', default_value='', choices=['', 'true', 'false'],
                              description='Skip initial-floor ordinary tasks and select ascending frontiers or measured supports. Empty uses exploration.yaml.'),
        # The exploration entry owns Gazebo, localization, GO2 control and SCAN.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(exploration_demo),
            launch_arguments={
                'sensor_profile_json':LaunchConfiguration('sensor_profile_json'),
                'localization_max_range':LaunchConfiguration('localization_max_range'),
                'fastlio_alignment_mode':LaunchConfiguration('fastlio_alignment_mode'),
                **{k:LaunchConfiguration(k) for k in ('ego_max_vel','ego_max_acc','ego_max_vy','ego_max_yaw_rate','local_backend','mapping_resolution','mapping_terrain_kernel','mapping_inflation_kernel','pct_compare_wait_budget','scan_execution_profile','scan_map_resolution')},
                **{k:LaunchConfiguration(k) for k in ('metrics_robot_reference_height','robot_reference_height','robot_radius')},
                **{name:LaunchConfiguration(name) for name in ('metrics_protocol_file', 'metrics_trial_id', 'metrics_resolution', 'metrics_height_tolerance', 'scan_max_vel', 'scan_max_vy', 'scan_max_yaw_rate', 'scan_max_acc')},
                **{name:LaunchConfiguration(name) for name in ('record_metrics','result_directory',
                    'metrics_floors','metrics_target_floor','metrics_single_floor','metrics_reference_file','metrics_voxel_reference_file',
                    'metrics_spawn_ground','metrics_max_sim_seconds','metrics_method',
                    'metrics_capture_wall_seconds','metrics_partial_run')},
                'world': LaunchConfiguration('world'),
                **{k:LaunchConfiguration(k) for k in ('x','y','z','yaw')},
                'localization_source': LaunchConfiguration('localization_source'),
                'control_start_delay': LaunchConfiguration('control_start_delay'),
                'start_rviz': 'false',
                'gazebo_gui': LaunchConfiguration('gazebo_gui'),
                'enable_ground_lidar': LaunchConfiguration('enable_ground_lidar'),
                'mission_return_home': LaunchConfiguration('mission_return_home'),
                'mission_home': LaunchConfiguration('mission_home'),
                'mission_target_height': LaunchConfiguration('mission_target_height'),
                'skip_start_floor_exploration': LaunchConfiguration('skip_start_floor_exploration'),
                'planner_safety': 'true',
                'scan_robot_radius': LaunchConfiguration('scan_robot_radius'),
                'layer_map_in_process': 'true',
            }.items()),
        # The combined executable owns both explorer and map nodes. RViz
        # still receives the unchanged complete map topics from the map node.
        OpaqueFunction(function=setup_rviz),
    ])
