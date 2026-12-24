"""Localization: picks methods from aze_core_localization_2d/methods/.

  odom (local, smooth, drifts):   odom_ekf  -> odom -> base_footprint
  global (map, corrects drift):   amcl          -> map -> odom  (needs a map and a lidar)
                                  slam_toolbox  -> map -> odom  (builds the map; needs a lidar)
  3D lidar: pointcloud_to_laserscan flattens /lidar_3d/points into /scan for either one.

    ros2 launch aze_core_localization_2d localization.launch.py params_file:=<robot localization.yaml> \
        map:=<map.yaml> lidar:=3d

Normally started by aze_interface main.launch.py with config/<robot>/localization.yaml,
which holds one section per node (ekf_filter_node, amcl, map_server, ...).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def method_launch(method):
    path = os.path.join(get_package_share_directory('aze_core_localization_2d'), 'methods', method, 'launch',
                        f'{method}.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError(f"localization method '{method}' not available: no {path}")
    return PythonLaunchDescriptionSource(path)


def launch_setup(context):
    args = {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context)}
    params = LaunchConfiguration('params_file').perform(context)
    if params:
        args['params_file'] = params
    get = lambda n: LaunchConfiguration(n).perform(context)
    actions = []
    odom = get('odom_method')
    if odom != 'none':
        actions.append(IncludeLaunchDescription(method_launch(odom), launch_arguments=args.items()))
    glob = get('global_method')
    if glob != 'none' and get('lidar') == '3d':
        params_file = params or os.path.join(get_package_share_directory('aze_core_localization_2d'),
                                             'methods', 'amcl', 'config', 'amcl.yaml')
        actions.append(Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                            name='pointcloud_to_laserscan', output='screen',
                            parameters=[params_file, {'use_sim_time': args['use_sim_time'] == 'true'}],
                            remappings=[('cloud_in', '/lidar_3d/points'), ('scan', '/scan')]))
    if glob != 'none':
        actions.append(IncludeLaunchDescription(method_launch(glob), launch_arguments=dict(
            args, map=get('map'), lidar=get('lidar')).items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='',
                              description="Robot's localization.yaml (default: each method's own config)"),
        DeclareLaunchArgument('odom_method', default_value='odom_ekf', description='odom_ekf | none'),
        DeclareLaunchArgument('global_method', default_value='amcl', description='amcl | slam_toolbox | none'),
        DeclareLaunchArgument('map', default_value='', description='Map yaml, for the global method'),
        DeclareLaunchArgument('lidar', default_value='3d', description='Lidar the global method uses: 3d | 2d'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
