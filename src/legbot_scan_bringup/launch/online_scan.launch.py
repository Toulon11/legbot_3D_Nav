"""Compatibility entry forwarding native SCAN launch and YAML defaults.

The experimental continuous geometry, reference-fit and terrain RPC profile
is retired. SCAN map resolution remains independent from PCT mapping.
"""
import os
import runpy
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def native_launch():
    return os.path.join(share('legbot_scan_bringup'),'launch','scan.launch.py')

def native_arguments():
    return [a for a in runpy.run_path(native_launch())['generate_launch_description']().entities
            if isinstance(a,DeclareLaunchArgument)]

def generate_launch_description():
    args=native_arguments()
    return LaunchDescription([*args,IncludeLaunchDescription(
        PythonLaunchDescriptionSource(native_launch()),
        launch_arguments={a.name:LaunchConfiguration(a.name) for a in args}.items())])
