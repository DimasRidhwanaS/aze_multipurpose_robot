"""Navigation: picks a method from aze_core_navigation_2d/methods/ (nav2 now).

    ros2 launch aze_core_navigation_2d navigation.launch.py params_file:=<robot navigation.yaml> lidar:=3d

Normally started by aze_interface main.launch.py with config/<robot>/navigation.yaml,
when localization has a map (AMCL running).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    method = get('method')
    path = os.path.join(get_package_share_directory('aze_core_navigation_2d'), 'methods', method, 'launch', f'{method}.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError(f"navigation method '{method}' not available: no {path}")
    args = {'lidar': get('lidar'), 'use_sim_time': get('use_sim_time'), 'cmd_vel_topic': get('cmd_vel_topic')}
    if get('params_file'):
        args['params_file'] = get('params_file')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='nav2', description='nav2'),
        DeclareLaunchArgument('params_file', default_value='', description="Robot's navigation.yaml (default: the method's own)"),
        DeclareLaunchArgument('lidar', default_value='3d', description='3d | 2d'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel', description='Where Nav2 sends commands'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
