"""slam_toolbox method: build a map while driving -> map -> odom (instead of AMCL).

    ros2 launch aze_core_localization_2d slam_toolbox.launch.py lidar:=3d use_sim_time:=true

The 2D scan comes from localization.launch.py (flattened 3D lidar, or the 2D lidar).
Save the map with: ros2 run nav2_map_server map_saver_cli -f ~/aze_maps/<name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

SCAN = {'3d': '/scan', '2d': '/lidar_2d/scan'}


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    lidar = get('lidar')
    if lidar not in SCAN:
        raise RuntimeError(f"slam_toolbox needs a lidar (3d | 2d), got lidar:={lidar}")
    params = get('params_file')
    common = {'use_sim_time': get('use_sim_time') == 'true'}
    return [
        LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                      namespace='', output='screen',
                      parameters=[params, common, {'scan_topic': SCAN[lidar], 'use_lifecycle_manager': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_slam',
             output='screen', parameters=[params, common]),
    ]


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_core_localization_2d'),
                           'methods', 'slam_toolbox', 'config', 'slam_toolbox.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default,
                              description='Parameters with slam_toolbox and lifecycle_manager_slam sections'),
        DeclareLaunchArgument('map', default_value='', description='Ignored (SLAM makes the map)'),
        DeclareLaunchArgument('lidar', default_value='3d', description='3d | 2d'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
