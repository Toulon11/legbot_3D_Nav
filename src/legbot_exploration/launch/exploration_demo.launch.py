"""按启动指南中的顺序启动仿真、自主探索相关节点。"""

# 导入 数学函数，如开方、向下取整和距离计算。
import math
from legbot_bringup.sensor_profile import sensor_profile
import yaml
# 导入 拼接安装后的启动文件路径。
import os
import shlex

# 导入 ament_index_python.packages 提供的类型或函数。
from ament_index_python.packages import get_package_share_directory as share
# 导入 launch 提供的类型或函数。
from launch import LaunchDescription
# 导入 launch.actions 提供的类型或函数。
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
# 导入 launch.launch_description_sources 提供的类型或函数。
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 导入 launch.substitutions 提供的类型或函数。
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from legbot_exploration.local_backend_limits import SPEED_KEYS, load_speed_limits


def include(package, filename, arguments=None):
    # 返回本函数计算得到的结果。
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share(package), 'launch', filename)),
        launch_arguments=(arguments or {}).items(),
    )


# 根据启动参数安排本次要启动的节点。
def setup(context):
    source = LaunchConfiguration('localization_source').perform(context)
    delay = float(LaunchConfiguration('control_start_delay').perform(context))
    # 延迟时间不能是 NaN、无穷大或负数，否则定时启动顺序失去意义。
    if not math.isfinite(delay) or delay < 0.0:
        raise RuntimeError('control_start_delay must be a finite, nonnegative number')

    profile_json=LaunchConfiguration('sensor_profile_json').perform(context)
    profile=sensor_profile(profile_json)
    truth = source == 'gazebo'
    odom = '/slam/global_odometry_base'
    cloud = '/slam/global_cloud_registered'
    sensor_pose = '/slam/odometry_lidar'
    label = {
        'gazebo': 'Gazebo ground truth',
        'fastlio': 'FAST-LIO2',
        'fastlivo': 'FAST-LIVO2',
    }[source]
    bringup = share('legbot_bringup')
    backend=LaunchConfiguration('local_backend').perform(context)
    config_path=(os.path.join(share('legbot_ego_bringup'),'config','native.yaml') if backend=='ego'
                 else os.path.join(bringup,'config','scan.yaml'))
    speed_limits=load_speed_limits(backend,{
        backend+'_'+key:LaunchConfiguration(backend+'_'+key).perform(context) for key in SPEED_KEYS
    },config_path)
    resolution=LaunchConfiguration('mapping_resolution').perform(context)
    if not resolution:
        with open(os.path.join(share('legbot_exploration'),'config','multi_layer_map.yaml')) as handle:
            resolution=str(yaml.safe_load(handle)['/online_layer_map']['ros__parameters']['xy_resolution'])
    if not math.isfinite(float(resolution)) or float(resolution)<=0:
        raise ValueError('mapping_resolution must be finite and positive')
    context.launch_configurations['mapping_resolution']=resolution
    world = LaunchConfiguration('world', default=os.path.join(
        bringup, 'worlds', 'Building.sdf')).perform(context)
    flat_world = os.path.basename(
        world) == 'ExplorationFlat.sdf'

    # 第一阶段：启动 Gazebo、传感器、控制器管理器和机器人。
    # 估计定位模式会关闭 Gazebo 的 odom→base TF，由定位器负责发布该坐标关系。
    actions = [include('legbot_bringup', 'simulation.launch.py', {
        'gui': LaunchConfiguration('gazebo_gui').perform(context),
        'world': world,
        **{k:LaunchConfiguration(k).perform(context) for k in ('x','y','z','yaw')},
        'navigation_source': 'ground_truth' if truth else 'fastlio',
        'sensor_profile_json':profile_json,
        'localization_max_range':LaunchConfiguration('localization_max_range').perform(context),
        'navigation_interface': 'global',
        'publish_ground_truth': 'true',
        'enable_ground_lidar': LaunchConfiguration('enable_ground_lidar').perform(context),
        **{target:speed_limits[source] for target,source in (
            ('command_max_vx','max_vel'),('command_max_vy','max_vy'),('command_max_yaw_rate','max_yaw_rate'))},
    })]

    if LaunchConfiguration('record_metrics').perform(context)=='true':
        parameters=dict(use_sim_time=True,world=world,localization_source=source,
            coverage_source=('pct_surfaces' if LaunchConfiguration('layer_map_in_process').perform(context)=='true'
                             else 'occupancy_grid'),
            surface_updates_topic=('/exploration/layers/surface_updates' if
                LaunchConfiguration('layer_map_in_process').perform(context)=='true' else ''),
            floor_definitions_json=ParameterValue(LaunchConfiguration('metrics_floors').perform(context),value_type=str),
            target_floor=LaunchConfiguration('metrics_target_floor').perform(context),
            single_floor=LaunchConfiguration('metrics_single_floor').perform(context),
            reference_file=LaunchConfiguration('metrics_reference_file').perform(context),
            voxel_reference_file=LaunchConfiguration('metrics_voxel_reference_file').perform(context),
            max_sim_seconds=float(LaunchConfiguration('metrics_max_sim_seconds').perform(context)),
            capture_wall_seconds=float(LaunchConfiguration('metrics_capture_wall_seconds').perform(context)),
            partial_run=LaunchConfiguration('metrics_partial_run').perform(context)=='true',
            start_floor_skip_option=ParameterValue(LaunchConfiguration('skip_start_floor_exploration').perform(context),value_type=str),
            comparison_protocol_file=LaunchConfiguration('metrics_protocol_file').perform(context),
            trial_id=int(LaunchConfiguration('metrics_trial_id').perform(context)),
            metric_resolution=float(LaunchConfiguration('metrics_resolution').perform(context)),
            surface_height_tolerance=float(LaunchConfiguration('metrics_height_tolerance').perform(context)),
            method_label=LaunchConfiguration('metrics_method').perform(context))
        result=LaunchConfiguration('result_directory').perform(context)
        if result:parameters['result_directory']=result
        height=LaunchConfiguration('metrics_robot_reference_height').perform(context)
        if height:parameters['robot_reference_height']=float(height)
        spawn=LaunchConfiguration('metrics_spawn_ground').perform(context)
        if spawn:
            import json
            parameters['spawn_ground']=list(map(float,json.loads(spawn)))
        recorder_runtime={}
        if parameters['voxel_reference_file']:
            from legbot_exploration.evaluation_runtime import evaluation_python
            recorder_runtime['prefix']=shlex.quote(evaluation_python())
        actions.append(Node(package='legbot_exploration',executable='record_exploration_metrics',
            **recorder_runtime,
            # Final 3D scoring has a 30s deadline. Do not kill the recorder at
            # the default 5s while it is committing an interrupted result.
            sigterm_timeout='45',sigkill_timeout='5',
            name='exploration_benchmark',output='screen',parameters=[
                os.path.join(bringup,'config','robot_geometry.yaml'),parameters]))

    # 第二阶段：只选一种定位和已配准点云来源；Gazebo 真值已由 simulation 启动。
    if source == 'fastlio':
        actions.append(include('legbot_bringup', 'fastlio.launch.py', {
            'use_sim_time': 'true',
            'publish_global': 'true',
            'config': os.path.join(bringup, 'config', 'fastlio_sim.yaml'),
            'input_cloud_topic':'/livox/points_filtered' if profile else '',
            'dense_publish':'true' if profile else '',
            'observation_min_range':str(profile.get('min_range',0.)),
            'observation_max_range':str(profile.get('max_range',0.)),
            'alignment_wait_for_stand':'true' if profile else 'false',
            'alignment_use_imu_gravity':'true' if profile else 'false',
            'alignment_mode':LaunchConfiguration('fastlio_alignment_mode').perform(context),
            'spawn_x':LaunchConfiguration('x').perform(context),
            'spawn_y':LaunchConfiguration('y').perform(context),
            'spawn_z':str(float(LaunchConfiguration('metrics_robot_reference_height').perform(context) or .32)) if profile else LaunchConfiguration('z').perform(context),
            'spawn_yaw':LaunchConfiguration('yaw').perform(context),
        }))
    elif source == 'fastlivo':
        actions.append(include('fast_livo', 'legbot_sim_livo.launch.py', {
            'use_sim_time': 'true',
            'publish_global': 'true',
            'use_rviz': 'false',
            'config': os.path.join(share('fast_livo'), 'config', 'legbot_sim.yaml'),
        }))

    # 后续阶段：依次启动 GO2 控制、SCAN、可选 RViz、探索节点。
    # 固定间隔仅用于排列顺序；控制与探索仍会等实时数据和就绪信号。
    if backend == 'ego':
        actions.extend([
            TimerAction(period=delay, actions=[include('legbot_bringup', 'go2_demo_control.launch.py', {
                'use_sim_time':'true', 'odom_topic':('/slam/startup_odometry_base' if profile and source=='fastlio' else odom), 'cloud_topic':cloud, 'localization_label':label})]),
            TimerAction(period=delay+1., actions=[include('legbot_ego_bringup', 'ego_native.launch.py', {
                'tasks':'true', 'use_sim_time':'true', 'frame_id':'map', 'odom_topic':odom,
                'support_cloud_topic':('' if profile and not profile.get('auxiliary') else '/ground_lidar/points_registered'),
                'cloud_topic':cloud, 'max_vel':speed_limits['max_vel'], 'max_acc':speed_limits['max_acc'],
                'max_vy':speed_limits['max_vy'], 'max_yaw_rate':speed_limits['max_yaw_rate']})])])
    else:
        actions.extend([
            TimerAction(period=delay, actions=[include(
                'legbot_bringup', 'go2_demo_control.launch.py', {
                    'use_sim_time': 'true',
                    'odom_topic': odom,
                    'cloud_topic': cloud,
                    'localization_label': label,
                })]),
            TimerAction(period=delay + 1.0, actions=[include(
                'legbot_scan_bringup',
                ('online_scan.launch.py' if LaunchConfiguration('scan_execution_profile').perform(context)=='online' else 'scan.launch.py'), {
                    'use_sim_time': 'true',
                    'navi_mode': '1',
                    'frame_id': 'map',
                    'odom_topic': odom,
                    'cloud_topic': cloud,
                    'sensor_pose_topic': sensor_pose,
                    'manual_goal_use_message_z': ('true' if LaunchConfiguration(
                        'layer_map_in_process').perform(context) == 'true' else 'false'),
                    'robot_radius': LaunchConfiguration('scan_robot_radius').perform(context),
                    'max_vel':speed_limits['max_vel'],
                    'max_acc':speed_limits['max_acc'],
                    'max_vy':speed_limits['max_vy'],
                    'max_vyaw':speed_limits['max_yaw_rate'],
                    **{target:LaunchConfiguration(source).perform(context) for target,source in
                       (('map_resolution','scan_map_resolution'),)
                       if LaunchConfiguration(source).perform(context)},
                })]),
        ])
    if LaunchConfiguration('start_rviz').perform(context) == 'true':
        actions.append(TimerAction(period=delay + 2.0, actions=[include(
            'legbot_bringup', 'local_navigation_rviz.launch.py', {
                'use_sim_time': 'true',
                'config': os.path.join(bringup, 'rviz', 'scan_exploration_global.rviz'),
            })]))
    actions.append(TimerAction(period=(0.0 if LaunchConfiguration(
        'layer_map_in_process').perform(context) == 'true' else delay + 3.0), actions=[include(
            'legbot_exploration', 'exploration.launch.py', {
                'use_sim_time': 'true',
                'observation_only': 'false',
                'local_backend':LaunchConfiguration('local_backend'),
                'sensor_profile_json':profile_json,
                'start_waypoint_coordinator': ('false' if LaunchConfiguration('local_backend').perform(context)=='ego' else 'true'),
                'flat_safety': 'true' if flat_world else 'false',
                'planner_safety': LaunchConfiguration('planner_safety').perform(context),
                'planner_occupancy_radius': (
                    LaunchConfiguration('scan_robot_radius').perform(context)
                    if flat_world or LaunchConfiguration('planner_safety').perform(context) == 'true'
                    else '0.0'),
                'planner_occupancy_resolution': resolution,
                'layer_map_in_process': LaunchConfiguration(
                    'layer_map_in_process').perform(context),
                **{k:LaunchConfiguration(k) for k in ('mapping_resolution','mapping_terrain_kernel','mapping_inflation_kernel','pct_compare_wait_budget')},
                **{k:LaunchConfiguration(k) for k in ('robot_reference_height','robot_radius')},
                'enable_ground_lidar': LaunchConfiguration('enable_ground_lidar').perform(context),
                'mission_return_home': LaunchConfiguration('mission_return_home'),
                'mission_home': LaunchConfiguration('mission_home'),
                'mission_target_height': LaunchConfiguration('mission_target_height'),
                'skip_start_floor_exploration': LaunchConfiguration('skip_start_floor_exploration').perform(context),
            })]))
    # 返回本函数计算得到的结果。
    return actions


# 声明 ros2 launch 可传入的参数与启动动作。
def generate_launch_description():
    # 返回本启动文件的参数及启动动作。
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
        DeclareLaunchArgument('result_directory',default_value='',
                              description='Empty: src/legbot_exploration/result; one unique file prefix per test.'),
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
        # 声明一个可由 ros2 launch 命令覆盖的启动参数。
        DeclareLaunchArgument(
            'localization_source', default_value='gazebo',
            choices=['gazebo', 'fastlio', 'fastlivo'],
            description='Gazebo truth, FAST-LIO2, or FAST-LIVO2.'),
        # 声明一个可由 ros2 launch 命令覆盖的启动参数。
        DeclareLaunchArgument(
            'control_start_delay', default_value='12.0',
            description='Seconds from launch start until GO2 high-level control starts.'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              choices=['true', 'false'],
                              description='Start the original SCAN RViz window.'),
        DeclareLaunchArgument('gazebo_gui', default_value='true',
                              choices=['true', 'false'],
                              description='Show the Gazebo GUI.'),
        DeclareLaunchArgument('planner_safety', default_value='false',
                              choices=['true', 'false'],
                              description='Require current SCAN occupancy for occupancy-based exploration.'),
        DeclareLaunchArgument('layer_map_in_process', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('enable_ground_lidar', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('skip_start_floor_exploration', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('scan_robot_radius', default_value='0.35',
                              description='SCAN local obstacle inflation radius in metres.'),
        # 等参数解析后才运行 setup，选择要启动的节点。
        OpaqueFunction(function=setup),
    ])
