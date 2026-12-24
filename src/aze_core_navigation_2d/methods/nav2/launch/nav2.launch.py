"""nav2 method: planner, controller, behaviors, BT navigator, velocity smoother.

    ros2 launch aze_core_navigation_2d nav2.launch.py lidar:=3d use_sim_time:=true

Needs map -> odom -> base_footprint (aze_core_localization_2d) and the map on /map.
The controller's /cmd_vel_nav goes through the velocity smoother to cmd_vel_topic
(/cmd_vel, or /cmd_vel_request when aze_core_safety sits in front of the wheels).
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SOURCES = {'3d': 'lidar_3d', '2d': 'lidar_2d'}
NODES = [  # (package, executable, remappings)
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'CMD_VEL_OUT')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
]


def params_for_lidar(path, lidar):
    """The params file with each costmap's obstacle layer reading only the fitted lidar."""
    with open(path) as f:
        params = yaml.safe_load(f)
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters'].get('obstacle_layer')
        if layer:
            layer['observation_sources'] = SOURCES[lidar]
    out = tempfile.NamedTemporaryFile('w', prefix='aze_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    lidar = get('lidar')
    if lidar not in SOURCES:
        raise RuntimeError(f"nav2 needs a lidar for obstacles (3d | 2d), got lidar:={lidar}")
    params = params_for_lidar(get('params_file'), lidar)
    common = {'use_sim_time': get('use_sim_time') == 'true'}
    out = get('cmd_vel_topic')
    nodes = [Node(package=pkg, executable=exe, name=exe, output='screen', parameters=[params, common],
                  remappings=[(a, out if b == 'CMD_VEL_OUT' else b) for a, b in remap])
             for pkg, exe, remap in NODES]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen', parameters=[params, common]))
    return nodes


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_core_navigation_2d'), 'methods', 'nav2', 'config', 'nav2.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default, description='Nav2 parameters'),
        DeclareLaunchArgument('lidar', default_value='3d', description='Lidar for obstacles: 3d | 2d'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel', description='Where the smoothed commands go'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
