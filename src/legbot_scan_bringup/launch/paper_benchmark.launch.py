"""Frozen four-floor measurement entry; launching this starts the simulation."""
import os
import json
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from legbot_exploration.comparison_metrics import load_protocol


def setup(context):
    path=LaunchConfiguration('protocol_file').perform(context);p=load_protocol(path)
    override=LaunchConfiguration('trial_id').perform(context)
    trial=int(override) if override else p['trial_id']
    if not 1<=trial<=p['repetitions']:raise ValueError('trial_id outside protocol repetition range')
    arguments={
        'local_backend':'scan',
        'world':os.path.join(share('legbot_bringup'),'worlds',p['world']),
        'localization_source':p['localization_source'],
        'record_metrics':'true','metrics_protocol_file':path,'metrics_trial_id':str(trial),
        'metrics_method':'legbot_online_pct','metrics_resolution':str(p['metric_resolution']),
        'metrics_floors':json.dumps(p['floors']),
        'metrics_target_floor':p['target_floor'],
        'metrics_spawn_ground':json.dumps(p['spawn_ground']),
        'metrics_robot_reference_height':str(p['robot_reference_height']),
        'mission_return_home':str(p['return_home']).lower(),
        'metrics_height_tolerance':str(p['surface_height_tolerance']),
        'metrics_max_sim_seconds':str(p['max_sim_seconds']),
        'skip_start_floor_exploration':str(p['skip_start_floor_exploration']).lower(),
        'enable_ground_lidar':str(p['enable_ground_lidar']).lower(),
        'scan_robot_radius':str(p['scan_robot_radius']),
        'robot_radius':str(p['scan_robot_radius']),
        'robot_reference_height':str(p['robot_reference_height']),
        'scan_max_vel':str(p['scan_max_vel']),
        'scan_max_vy':str(p.get('scan_max_lateral_vel',p['scan_max_vel'])),
        'scan_max_yaw_rate':str(p.get('scan_max_yaw_rate',1.0)),'scan_max_acc':str(p['scan_max_acc']),
        'mapping_resolution':str(p['map_resolution']),
        'scan_map_resolution':str(p['scan_map_resolution']),
        'scan_execution_profile':p['scan_execution_profile'],
        'pct_compare_wait_budget':LaunchConfiguration('pct_compare_wait_budget').perform(context),
        'mapping_terrain_kernel':str(p['map_traversability_kernel_size']),
        'mapping_inflation_kernel':str(p['map_inflation_kernel_size']),
        'result_directory':LaunchConfiguration('result_directory').perform(context),
        'gazebo_gui':LaunchConfiguration('gazebo_gui').perform(context),
        'show_layer_rviz':LaunchConfiguration('show_layer_rviz').perform(context),
        'x':str(p['spawn_ground'][0]),'y':str(p['spawn_ground'][1]),
        'z':str(p['spawn_body_z']),'yaw':str(p['spawn_yaw'])}
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        share('legbot_exploration'),'launch','cross_layer_test.launch.py')),launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('protocol_file',default_value=os.path.join(share('legbot_scan_bringup'),'config','paper_benchmark.json')),
        DeclareLaunchArgument('pct_compare_wait_budget',default_value='3.0'),
        DeclareLaunchArgument('trial_id',default_value='',description='Empty: read trial_id from the protocol configuration'),
        DeclareLaunchArgument('result_directory',default_value=''),
        DeclareLaunchArgument('gazebo_gui',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('show_layer_rviz',default_value='true',choices=['true','false']),
        OpaqueFunction(function=setup)])
