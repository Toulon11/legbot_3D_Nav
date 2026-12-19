"""启动一个探索节点，并可选同时启动 SCAN 直达航点协调器。"""

# 导入 拼接安装后的启动文件路径。
import os
import json
import math
import tempfile
import yaml

# 导入 ament_index_python.packages 提供的类型或函数。
from ament_index_python.packages import get_package_share_directory as share
# 导入 launch 提供的类型或函数。
from launch import LaunchDescription
# 导入 launch.actions 提供的类型或函数。
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
# 导入 launch.launch_description_sources 提供的类型或函数。
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 导入 launch.substitutions 提供的类型或函数。
from launch.substitutions import LaunchConfiguration
# 导入 launch_ros.actions 提供的类型或函数。
from launch_ros.actions import Node
# 导入 launch_ros.parameter_descriptions 提供的类型或函数。
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from launch.event_handlers import OnShutdown
from legbot_bringup.sensor_profile import observation_parameters


class RosParameterDumper(yaml.SafeDumper):
    """ROS's native YAML parser rejects anchors/aliases, including nested ones."""
    def ignore_aliases(self,data):return True


# 根据启动参数安排本次要启动的节点。
def setup(context):
    odom = '/slam/global_odometry_base'
    cloud = '/slam/global_cloud_registered'
    sensor_pose = '/slam/odometry_lidar'
    use_sim_time = LaunchConfiguration('use_sim_time')
    flat_safety = LaunchConfiguration('flat_safety').perform(context) == 'true'
    planner_safety = LaunchConfiguration('planner_safety').perform(context) == 'true'
    combined_layer_map = LaunchConfiguration('layer_map_in_process').perform(context) == 'true'
    skip_start_floor = LaunchConfiguration('skip_start_floor_exploration').perform(context)

    # 将计算结果保存为 actions（启动文件返回的启动动作列表）。
    actions = []
    if LaunchConfiguration('start_waypoint_coordinator').perform(context) == 'true':
        # 把本次结果放入容器，供下一轮处理。
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share('legbot_scan_bringup'), 'launch', 'scan_waypoints.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'mode': 'direct',
                'input_topic': '/scan/waypoint_input',
                'odom_topic': odom,
                'frame_id': 'map',
                'ready_topic': '/go2/demo_ready',
                'reach_z': '0.25' if combined_layer_map else '0.0',
            }.items()))
    # 把本次结果放入容器，供下一轮处理。
    overrides = {
        **observation_parameters(LaunchConfiguration('sensor_profile_json').perform(context)),
        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        **({target:convert(LaunchConfiguration(source).perform(context))
            for target,source,convert in (('xy_resolution','mapping_resolution',float),
                ('pct_traversability_kernel_size','mapping_terrain_kernel',int),
                ('pct_inflation_kernel_size','mapping_inflation_kernel',int))
            if LaunchConfiguration(source).perform(context)} if combined_layer_map else {}),
        **{key:float(LaunchConfiguration(key).perform(context))
           for key in ('robot_reference_height','robot_radius') if LaunchConfiguration(key).perform(context)},
        'observation_only': ParameterValue(
            LaunchConfiguration('observation_only'), value_type=bool),
        'base_odom_topic': odom,
        'sensor_odom_topic': sensor_pose,
        'cloud_topic': cloud,
        'frame_id': 'map',
        'mission_return_home': ParameterValue(LaunchConfiguration('mission_return_home'),value_type=bool),
        'mission_target_height': ParameterValue(LaunchConfiguration('mission_target_height'),value_type=float),
        'auxiliary_cloud_topic': ParameterValue('/ground_lidar/points_registered' if
            LaunchConfiguration('enable_ground_lidar').perform(context) == 'true' else '', value_type=str),
        # Standalone flat mode has no shared PCT map. Combined mode
        # reads frontier_source from exploration.yaml unchanged.
        **({'frontier_source': 'occupancy'} if not combined_layer_map else {}),
        **({'skip_start_floor_exploration': skip_start_floor == 'true'} if skip_start_floor else {}),
        **({'planner_occupancy_resolution':float(LaunchConfiguration('planner_occupancy_resolution').perform(context))}
           if LaunchConfiguration('planner_occupancy_resolution').perform(context) else {}),
        **({'pct_compare_wait_budget':float(LaunchConfiguration('pct_compare_wait_budget').perform(context))}
           if LaunchConfiguration('pct_compare_wait_budget').perform(context) else {}),
        'planner_occupancy_radius': float(
            LaunchConfiguration('planner_occupancy_radius').perform(context)),
        # Body geometry comes from robot_geometry.yaml in every mode.
        **({'global_search': True,
            'bounds_relative_to_start': True,
            'exploration_min_x': -4.5,
            'exploration_max_x': 26.5,
            'exploration_min_y': -21.5,
            'exploration_max_y': 9.5,
            'require_planner_occupancy': True} if flat_safety else {}),
        **({'require_planner_occupancy': True}
           if planner_safety and not flat_safety else {}),
    }
    if LaunchConfiguration('local_backend').perform(context)=='ego':
        overrides.update(planner_occupancy_topic='/ego/grid_map/occupancy_inflate',
                         planner_raw_occupancy_topic='/ego/grid_map/occupancy')
        if observation_parameters(LaunchConfiguration('sensor_profile_json').perform(context)):
            with open(os.path.join(share('legbot_bringup'),'config','ego.yaml')) as stream:
                ego_map=yaml.safe_load(stream)['ego_planner_node']['ros__parameters']
            overrides['planner_raw_occupancy_body_resolution']=float(ego_map['grid_map.resolution'])
    home=LaunchConfiguration('mission_home').perform(context)
    if home:
        home=json.loads(home)
        if (not isinstance(home,list) or len(home)!=3 or
                any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in home)):
            raise ValueError('mission_home must be three finite ground coordinates')
        overrides['mission_home']=[float(v) for v in home]
    if observation_parameters(LaunchConfiguration('sensor_profile_json').perform(context)):
        overrides.update(free_ray_cloud_topic='/slam/global_free_rays',free_ray_origin_topic='/slam/free_ray_origin')
    parameter_override = overrides
    if combined_layer_map:
        # A named /online_layer_map section beats a wildcard inline dictionary
        # even when the wildcard is passed later. Override both actual node
        # scopes explicitly because one process owns these two ROS nodes.
        resolved=evaluate_parameters(context,normalize_parameters([overrides]))[0]
        with tempfile.NamedTemporaryFile(mode='w',prefix='legbot_combined_parameters_',suffix='.yaml',delete=False) as handle:
            yaml.dump({node:{'ros__parameters':resolved}
                       for node in ('/legbot_explorer','/online_layer_map')},handle,Dumper=RosParameterDumper)
            parameter_override=handle.name
        def cleanup(_context):
            try:os.unlink(parameter_override)
            except FileNotFoundError:pass
            return []
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
    actions.append(Node(
        package='legbot_exploration',
        executable='combined_exploration_cpp',
        arguments=['--exploration-mode=' + ('combined' if combined_layer_map else 'flat')],
        name=None if combined_layer_map else 'legbot_explorer',
        output='screen',
        parameters=[
            os.path.join(share('legbot_exploration'), 'config', 'exploration.yaml'),
            os.path.join(share('legbot_bringup'), 'config', 'robot_geometry.yaml'),
            *([os.path.join(share('legbot_exploration'), 'config',
                            'multi_layer_map.yaml')] if combined_layer_map else []),
            parameter_override,
        ],
    ))
    # 返回本函数计算得到的结果。
    return actions


# 声明 ros2 launch 可传入的参数与启动动作。
def generate_launch_description():
    # 返回本启动文件的参数及启动动作。
    return LaunchDescription([
        DeclareLaunchArgument('local_backend',default_value='scan',choices=['scan','ego']),
        DeclareLaunchArgument('robot_reference_height',default_value=''),
        DeclareLaunchArgument('robot_radius',default_value=''),
        DeclareLaunchArgument('planner_occupancy_resolution',default_value=''),
        DeclareLaunchArgument('pct_compare_wait_budget',default_value=''),
        DeclareLaunchArgument('mapping_resolution',default_value='',description='Empty: use multi_layer_map.yaml'),
        DeclareLaunchArgument('mapping_terrain_kernel',default_value='',description='Empty: use multi_layer_map.yaml'),
        DeclareLaunchArgument('mapping_inflation_kernel',default_value='',description='Empty: use multi_layer_map.yaml'),
        DeclareLaunchArgument('mission_return_home',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('mission_home',default_value=''),
        DeclareLaunchArgument('mission_target_height',default_value='4.43'),
        DeclareLaunchArgument('sensor_profile_json',default_value=''),
        DeclareLaunchArgument('fastlio_alignment_mode',default_value='gazebo_truth',choices=['gazebo_truth','spawn_pose']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('observation_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_waypoint_coordinator', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('flat_safety', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('planner_safety', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('planner_occupancy_radius', default_value='0.0'),
        DeclareLaunchArgument('layer_map_in_process', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('enable_ground_lidar', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('skip_start_floor_exploration', default_value='', choices=['', 'true', 'false'],
                              description='Use shared exploration to recognize stairs, then leave the initial floor early. Empty uses exploration.yaml.'),
        # 等参数解析后才运行 setup，选择要启动的节点。
        OpaqueFunction(function=setup),
    ])
