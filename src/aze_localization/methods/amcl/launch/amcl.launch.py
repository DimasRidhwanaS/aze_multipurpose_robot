"""amcl method: map_server + AMCL (+ pointcloud_to_laserscan for a 3D lidar) -> map -> odom.

    ros2 launch aze_localization amcl.launch.py map:=<map.yaml> lidar:=3d use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

# where each lidar's scan comes from
SCAN = {'3d': '/scan',               # flattened from /lidar_3d/points below
        '2d': '/lidar_2d/scan'}


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    params = get('params_file')
    lidar = get('lidar')
    use_sim_time = get('use_sim_time') == 'true'
    if lidar not in SCAN:
        raise RuntimeError(f"amcl needs a lidar (3d | 2d), got lidar:={lidar}")
    map_file = get('map')
    if not os.path.isfile(map_file):
        raise RuntimeError(f"amcl: map not found: '{map_file}'")

    common = {'use_sim_time': use_sim_time}
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, common, {'yaml_filename': map_file}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, common, {'scan_topic': SCAN[lidar]}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[params, common]),
    ]
    if lidar == '3d':
        nodes.append(Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                          name='pointcloud_to_laserscan', output='screen',
                          parameters=[params, common],
                          remappings=[('cloud_in', '/lidar_3d/points'), ('scan', SCAN['3d'])]))
    return nodes


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_localization'),
                           'methods', 'amcl', 'config', 'amcl.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default,
                              description='Parameters with map_server, amcl, lifecycle and pointcloud_to_laserscan sections'),
        DeclareLaunchArgument('map', description='Map yaml (map_server format)'),
        DeclareLaunchArgument('lidar', default_value='3d', description='3d | 2d'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
