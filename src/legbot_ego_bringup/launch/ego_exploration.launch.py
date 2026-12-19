"""Paper entry: online PCT exploration and native EGO with frozen measurements."""
import os
import json
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from legbot_exploration.comparison_metrics import load_protocol
from legbot_exploration import reference_preparation


def setup(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    path=get('protocol_file');p=load_protocol(path)
    if p.get('local_backend')!='ego':
        raise ValueError('EGO paper entry requires local_backend=ego protocol')
    trial=int(get('trial_id') or p['trial_id'])
    if not 1<=trial<=p['repetitions']:raise ValueError('trial_id outside protocol repetition range')
    if p.get('voxel_evaluation',{}).get('enabled'):
        from legbot_exploration.benchmark_metrics import default_result_root
        # The frozen reference depends on geometry/protocol, not the directory
        # selected for a particular trial's output. Share the signature cache.
        cache=default_result_root()/'.reference_cache'
        return reference_preparation.prepare_actions(protocol_file=path,
            world=os.path.join(share('legbot_bringup'),'worlds',p['world']),
            models=os.path.join(share('legbot_bringup'),'models'),cache=cache,
            timeout=p['voxel_evaluation']['reference_build_timeout_seconds'],
            on_ready=lambda references:navigation(context,path,p,trial,references))
    return navigation(context,path,p,trial,{})


def navigation(context,path,p,trial,references):
    get=lambda key:LaunchConfiguration(key).perform(context)
    arguments={
        'local_backend':'ego','record_metrics':'true',
        'world':os.path.join(share('legbot_bringup'),'worlds',p['world']),
        'localization_source':p['localization_source'],
        'localization_max_range':str(p.get('localization_max_range',p['sensor_max_range'])),
        'sensor_profile_json':json.dumps(p.get('sensor_profile',{})),
        'fastlio_alignment_mode':p.get('fastlio_alignment_mode','gazebo_truth'),
        **{'ego_'+key:get(key) or str(p['ego_'+key]) for key in
           ('max_vel','max_acc','max_vy','max_yaw_rate')},
        'mapping_resolution':get('mapping_resolution') or str(p['map_resolution']),
        'mapping_terrain_kernel':str(p['map_traversability_kernel_size']),
        'mapping_inflation_kernel':str(p['map_inflation_kernel_size']),
        'robot_radius':str(p['robot_radius']),
        'robot_reference_height':str(p['robot_reference_height']),
        'mission_return_home':str(p['return_home']).lower(),
        'mission_home':json.dumps(p['spawn_ground']),
        'mission_target_height':str(next(f['height'] for f in p['floors'] if f['name']==p['target_floor'])),
        'skip_start_floor_exploration':str(p['skip_start_floor_exploration']).lower(),
        'enable_ground_lidar':str(p['enable_ground_lidar']).lower(),
        'metrics_reference_file':references.get('ground',''),
        'metrics_voxel_reference_file':references.get('voxel',''),
        'metrics_protocol_file':path,'metrics_trial_id':str(trial),
        'metrics_method':'legbot_online_pct_ego_native',
        'metrics_resolution':str(p['metric_resolution']),
        'metrics_floors':json.dumps(p['floors']),'metrics_target_floor':p['target_floor'],
        'metrics_spawn_ground':json.dumps(p['spawn_ground']),
        'metrics_robot_reference_height':str(p['robot_reference_height']),
        'metrics_height_tolerance':str(p['surface_height_tolerance']),
        'metrics_max_sim_seconds':str(p['max_sim_seconds']),
        **{key:get(key) for key in ('gazebo_gui','show_layer_rviz','result_directory')},
        'x':str(p['spawn_ground'][0]),'y':str(p['spawn_ground'][1]),
        'z':str(p['spawn_body_z']),'yaw':str(p['spawn_yaw'])}
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        share('legbot_exploration'),'launch','cross_layer_test.launch.py')),
        launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('protocol_file',default_value=os.path.join(
            share('legbot_ego_bringup'),'config','paper_benchmark.json')),
        DeclareLaunchArgument('trial_id',default_value='',description='Empty: protocol trial_id'),
        DeclareLaunchArgument('result_directory',default_value=''),
        DeclareLaunchArgument('max_vel',default_value='',description='Empty: EGO paper protocol'),
        DeclareLaunchArgument('max_acc',default_value=''),
        DeclareLaunchArgument('max_vy',default_value=''),
        DeclareLaunchArgument('max_yaw_rate',default_value=''),
        DeclareLaunchArgument('mapping_resolution',default_value='',description='Empty: protocol map_resolution'),
        DeclareLaunchArgument('gazebo_gui',default_value='true'),
        DeclareLaunchArgument('show_layer_rviz',default_value='true'),
        OpaqueFunction(function=setup)])
