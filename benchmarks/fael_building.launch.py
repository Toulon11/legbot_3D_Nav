"""Common GO2/single-LiDAR simulation and EGO backend, without our explorer."""
import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def include(package, file, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        share(package), 'launch', file)), launch_arguments=arguments.items())


def generate_launch_description():
    protocol=os.environ.get('LEGBOT_BENCHMARK_PROTOCOL',str(Path(__file__).parent/'src_protocol.json'))
    p = json.loads(Path(protocol).read_text())
    return LaunchDescription([
        include('legbot_bringup', 'simulation.launch.py',
            world=os.path.join(share('legbot_bringup'), 'worlds', p['world']),
            navigation_source='ground_truth', navigation_interface='global',
            publish_ground_truth='true', gui='false', enable_camera='true',
            enable_ground_lidar='false', sensor_profile_json=json.dumps(p['sensor_profile']),
            localization_max_range='4.0', command_max_vx='1.0', command_max_vy='1.0',
            command_max_yaw_rate='1.0',
            x=str(p['spawn_ground'][0]), y=str(p['spawn_ground'][1]),
            z=str(p['spawn_body_z']), yaw=str(p['spawn_yaw'])),
        include('legbot_ego_bringup', 'ego_native.launch.py', tasks='false',
            standalone_preprocess_reference='false',
            max_vel='1.0', max_acc='0.5', max_vy='1.0', max_yaw_rate='1.0',
            use_sim_time='true'),
        TimerAction(period=12., actions=[Node(package='legbot_bringup',
            executable='go2_demo_sequencer', name='go2_demo_sequencer', output='screen',
            parameters=[os.path.join(share('legbot_bringup'), 'config', 'go2_execution.yaml'),
                {'use_sim_time': True, 'odom_topic': '/slam/global_odometry_base',
                 'cloud_topic': '/slam/global_cloud_registered',
                 'localization_label': 'baseline adapter / Gazebo truth'}],
            remappings=[('/scan/planning/bspline', '/ego/startup/bspline'),
                ('/scan/plan_ready', '/ego/startup/plan_ready'),
                ('/exploration/task_active', '/ego/startup/task_active')])]),
    ])
