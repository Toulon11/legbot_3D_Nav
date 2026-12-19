"""GO2/HIMLoco on Gazebo Harmonic. Launching this file starts simulation."""
import os
import xacro
import yaml
import math
from legbot_bringup.sensor_profile import sensor_profile, observation_parameters
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    cfg = lambda key: LaunchConfiguration(key).perform(context)
    use_ground_truth = cfg('navigation_source') == 'ground_truth'
    global_interface = cfg('navigation_interface') == 'global'
    publish_ground_truth = cfg('publish_ground_truth') == 'true'
    diagnose_fastlio = cfg('diagnose_fastlio') == 'true'
    profile=sensor_profile(cfg('sensor_profile_json'))
    localization_range=float(cfg('localization_max_range') or profile.get('max_range',0.))
    if not math.isfinite(localization_range) or localization_range<profile.get('max_range',0.) or localization_range>40.:
        raise ValueError('localization range must cover the observation range and fit the physical 40m sensor')
    auxiliary=profile.get('auxiliary',{})
    if profile and (cfg('enable_ground_lidar')=='true')!=bool(auxiliary):
        raise ValueError('auxiliary sensor enable differs from physical sensor profile')
    if use_ground_truth and not publish_ground_truth:
        raise RuntimeError(
            'navigation_source:=ground_truth requires publish_ground_truth:=true')
    if diagnose_fastlio and not publish_ground_truth:
        raise RuntimeError(
            'diagnose_fastlio:=true requires publish_ground_truth:=true')
    if diagnose_fastlio and use_ground_truth:
        raise RuntimeError(
            'diagnose_fastlio:=true is an evaluation mode for navigation_source:=fastlio')
    if cfg('publish_ground_truth') == 'false' and cfg('synthetic_stair_cloud') == 'true':
        raise RuntimeError('synthetic_stair_cloud requires publish_ground_truth:=true; use the simulated LiDAR with FAST-LIO otherwise')
    controller_files = {
        'himloco': 'gazebo.yaml',
        'legged_gym': 'legged_gym_controller.yaml',
        'stairs_trot': 'stairs_trot_controller.yaml',
        'robot_lab': 'robot_lab_controller.yaml',
        'go2_cts': 'go2_cts_controller.yaml',
        'mjlab_flat': 'mjlab_flat_controller.yaml',
        'moe_cts_77k': 'moe_cts_77k_controller.yaml',
    }
    controller_file = controller_files[cfg('policy_profile')]
    with open(os.path.join(share('legbot_bringup'), 'config', 'robot_geometry.yaml')) as stream:
        geometry = yaml.safe_load(stream)['/**']['ros__parameters']
    sensor_mappings = {key: str(value) for key, value in geometry.items() if key.startswith('ground_lidar_')}
    if profile:
        sensor_mappings.update({name:str(v) for name,v in zip(
            ('lidar_x','lidar_y','lidar_z','lidar_roll','lidar_pitch','lidar_yaw'),
            (*profile['mount_xyz'],*profile['mount_rpy']))})
    if auxiliary:
        sensor_mappings.update({k:str(v) for k,v in observation_parameters(profile).items() if k.startswith('ground_lidar_')})
    description = xacro.process_file(os.path.join(share('go2_description'), 'xacro/robot.xacro'),
                                     mappings={**sensor_mappings, 'GAZEBO': 'true', 'CLASSIC': 'false',
                                               'ENABLE_LIDAR': cfg('enable_lidar'),
                                               'ENABLE_GROUND_LIDAR': cfg('enable_ground_lidar'),
                                               'ENABLE_CAMERA': cfg('enable_camera'),
                                               'controller_config': os.path.join(share('go2_description'), 'config', controller_file)}).toxml()
    world = cfg('world')
    gz_args = ['-r', '-v', '3']
    if cfg('gui') == 'false':
        gz_args.append('-s')
        if cfg('headless_rendering') == 'true':
            gz_args.append('--headless-rendering')
    gz_args.append(world)
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'tower', '-topic', '/go2/robot_description', '-name', 'go2',
                            '-x', cfg('x'), '-y', cfg('y'), '-z', cfg('z'), '-Y', cfg('yaw')])
    spawners = [Node(package='controller_manager', executable='spawner', output='screen',
                     arguments=[name, '--controller-manager', '/controller_manager', '--controller-manager-timeout', '120'])
                for name in ['joint_state_broadcaster', 'imu_sensor_broadcaster', 'rl_quadruped_controller']]
    def next_on_success(next_actions):
        def callback(event, context):
            return next_actions if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='GO2 startup process failed'))]
        return callback
    bridge_arguments = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/livox/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    bridge_remappings = [('/livox/scan/points', '/livox/points_raw')]
    if cfg('enable_ground_lidar') == 'true':
        bridge_arguments.append('/ground_lidar/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked')
        bridge_remappings.append(('/ground_lidar/scan/points', '/ground_lidar/points_raw'))
    if publish_ground_truth:
        bridge_arguments.append('/go2/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')
        bridge_remappings.append(('/go2/odometry', '/Odometry_gazebo'))
    # Do not publish a second odom -> base authority while FAST-LIO owns that
    # transform.  Gazebo pose TF is only part of the explicit truth pipeline.
    if use_ground_truth:
        bridge_arguments.append('/go2/pose_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        bridge_remappings.append(('/go2/pose_tf', '/tf'))
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'use_sim_time': True}], arguments=bridge_arguments,
        remappings=bridge_remappings)
    resource_path = os.path.join(share('legbot_bringup'), 'models')
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resource_path += os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH']
    package_share = share('legbot_bringup')
    robot_geometry = os.path.join(package_share, 'config', 'robot_geometry.yaml')
    workspace_root = os.path.abspath(os.path.join(package_share, '..', '..', '..', '..'))
    diagnostic_overlay = os.path.join(
        workspace_root, '.deps', 'diagnostic_updater_4.2.7', 'opt', 'ros', 'jazzy', 'lib')
    library_path = os.environ.get('LD_LIBRARY_PATH', '')
    bundled_library_dirs = [
        os.path.join(workspace_root, 'third_party', 'libtorch', 'lib'),
        os.path.join(workspace_root, 'third_party', 'onnxruntime', 'lib'),
        diagnostic_overlay,
    ]
    for directory in reversed(bundled_library_dirs):
        if os.path.isdir(directory):
            library_path = directory + (os.pathsep + library_path if library_path else '')
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('LD_LIBRARY_PATH', library_path),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('ros_gz_sim'), 'launch/gz_sim.launch.py')),
                                 launch_arguments={'gz_args': ' '.join(gz_args)}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}],
             remappings=[('robot_description', '/go2/robot_description')]),
        bridge,
        *([Node(package='legbot_bringup',executable='cloud_transform',name='lidar_input_filter',
                parameters=[robot_geometry,{'use_sim_time':True,'filter_only':True,
                    'input_topic':'/livox/points_raw','output_topic':'/livox/points_filtered',
                    'lidar_min_range':profile['min_range'],'lidar_max_range':localization_range}])]
          if profile else []),
        *([Node(package='legbot_bringup',executable='cloud_transform',name='main_free_ray_transform',
                parameters=[robot_geometry,{'use_sim_time':True,'target_frame':'map' if global_interface else 'odom',
                    'publish_free_only':True,'input_topic':'/livox/points_raw',
                    'output_topic':'/slam/global_free_rays','pose_topic':'/slam/free_ray_origin',
                    'lidar_min_range':profile['min_range'],'lidar_max_range':profile['max_range']}])]
          if profile else []),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=next_on_success([spawners[0]]))),
        RegisterEventHandler(OnProcessExit(target_action=spawners[0], on_exit=next_on_success([spawners[1]]))),
        RegisterEventHandler(OnProcessExit(target_action=spawners[1], on_exit=next_on_success([spawners[2]]))),
        spawn,
        *([Node(package='legbot_bringup', executable='cloud_transform',
                parameters=[robot_geometry, {'use_sim_time': True, 'target_frame': 'odom',
                    'input_topic':'/livox/points_filtered' if profile else '/livox/points_raw',
                    **({'lidar_max_range':profile['max_range']} if profile else {})}])]
          if use_ground_truth else []),
        *([Node(package='legbot_bringup', executable='cloud_transform',
                name='ground_lidar_transform', parameters=[robot_geometry, {
                    'use_sim_time': True, 'target_frame': 'map' if global_interface else 'odom',
                    'input_topic': '/ground_lidar/points_raw',
                    'output_topic': '/ground_lidar/points_registered',
                    'pose_topic': '/ground_lidar/odometry_lidar',
                    **({'lidar_min_range':auxiliary['min_range'],'lidar_max_range':auxiliary['max_range']} if auxiliary else {}),
                }])] if cfg('enable_ground_lidar') == 'true' else []),
        Node(package='legbot_bringup', executable='go2_command_adapter', parameters=[{
            'use_sim_time': True,
            'odom_topic': '/slam/global_odometry_base' if global_interface else (
                '/Odometry_gazebo' if use_ground_truth else '/fast_lio/odometry_base'),
            'cloud_topic': '/slam/global_cloud_registered' if global_interface else (
                '/livox/points_world' if use_ground_truth else '/fast_lio/cloud_registered'),
            # Gazebo is intentionally slower than wall time while FAST-LIO and
            # RViz are active. Avoid chopping a valid locomotion command between
            # simulated sensor frames.
            'command_timeout': 2.0,
            'navigation_timeout': 2.0,
            'require_navigation_data': cfg('require_navigation_data') == 'true',
            **{name:float(cfg(argument)) for name,argument in (
                ('max_vx','command_max_vx'),('max_vy','command_max_vy'),('max_yaw_rate','command_max_yaw_rate'))
               if cfg(argument)},
        }]),
        *([Node(package='legbot_bringup', executable='global_navigation_adapter',
                parameters=[{'use_sim_time': True, 'source': 'gazebo',
                    **({'observation_min_range':profile['min_range'],
                        'observation_max_range':profile['max_range']} if profile else {})}])]
          if use_ground_truth and global_interface else []),
        *([Node(package='legbot_bringup', executable='stair_cloud_sim', output='screen',
               parameters=[{'use_sim_time': True, 'odom_topic': '/Odometry_gazebo',
                            'scene_type': cfg('synthetic_scene'),
                            'include_risers': cfg('synthetic_include_risers') == 'true'}])]
          if cfg('synthetic_stair_cloud') == 'true' else []),
        *([Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'])] if use_ground_truth else []),
        *([Node(package='legbot_bringup', executable='fastlio_truth_monitor', output='screen',
               parameters=[{'use_sim_time': True}])]
          if diagnose_fastlio else []),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensor_profile_json',default_value=''),
        DeclareLaunchArgument('localization_max_range',default_value=''),
        # FAST-LIO is the normal navigation source. Gazebo truth can be
        # published independently for evaluation without entering control.
        DeclareLaunchArgument('navigation_source', default_value='fastlio',
                              choices=['fastlio', 'ground_truth']),
        DeclareLaunchArgument('navigation_interface', default_value='legacy',
                              choices=['legacy', 'global']),
        DeclareLaunchArgument('publish_ground_truth', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('diagnose_fastlio', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('headless_rendering', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_ground_lidar', default_value='false', choices=['true', 'false'],
                              description='Add the optional downward-facing simulation LiDAR.'),
        DeclareLaunchArgument('enable_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('require_navigation_data', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('command_max_vx',default_value=''),
        DeclareLaunchArgument('command_max_vy',default_value=''),
        DeclareLaunchArgument('command_max_yaw_rate',default_value=''),
        DeclareLaunchArgument('synthetic_stair_cloud', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('synthetic_scene', default_value='stairs', choices=['stairs', 'stairs_obstacles', 'flat']),
        DeclareLaunchArgument('synthetic_include_risers', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('policy_profile', default_value='moe_cts_77k',
                              choices=['himloco', 'legged_gym', 'stairs_trot', 'robot_lab', 'go2_cts',
                                       'mjlab_flat', 'moe_cts_77k']),
        DeclareLaunchArgument('world', default_value=os.path.join(share('legbot_bringup'), 'worlds/Building.sdf')),
        # Building.sdf starts in the flat western half. Driving east first
        # exercises obstacle avoidance, then reaches the multi-storey stairs.
        DeclareLaunchArgument('x', default_value='-27.0'), DeclareLaunchArgument('y', default_value='6.0'),
        DeclareLaunchArgument('z', default_value='0.50'), DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=setup),
    ])
