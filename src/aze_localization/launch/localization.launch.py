"""Localization: picks methods from aze_localization/methods/.

  odom (local, smooth, drifts):   odom_ekf  -> odom -> base_footprint
  global (map, corrects drift):   amcl      -> map -> odom          [step 14]

    ros2 launch aze_localization localization.launch.py params_file:=<robot localization.yaml>

Normally started by aze_interface main.launch.py with config/<robot>/localization.yaml,
which holds one section per node (ekf_filter_node, amcl, ...).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def method_launch(method):
    path = os.path.join(get_package_share_directory('aze_localization'), 'methods', method, 'launch',
                        f'{method}.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError(f"localization method '{method}' not available: no {path}")
    return PythonLaunchDescriptionSource(path)


def launch_setup(context):
    args = {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context)}
    params = LaunchConfiguration('params_file').perform(context)
    if params:
        args['params_file'] = params
    odom = LaunchConfiguration('odom_method').perform(context)
    return [IncludeLaunchDescription(method_launch(odom), launch_arguments=args.items())] if odom != 'none' else []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='',
                              description="Robot's localization.yaml (default: each method's own config)"),
        DeclareLaunchArgument('odom_method', default_value='odom_ekf', description='odom_ekf | none'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
