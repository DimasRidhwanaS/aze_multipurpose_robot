"""Patrol a route with Nav2, or record one from RViz clicks (needs Nav2 running).

    ros2 launch aze_core_navigation_2d patrol.launch.py route:=office_loop      # routes/office_loop.yaml
    ros2 launch aze_core_navigation_2d patrol.launch.py route:=~/aze_routes/mine.yaml loops:=1
    ros2 launch aze_core_navigation_2d patrol.launch.py record:=~/aze_routes/mine.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('route', default_value='', description='Route name in aze_core_navigation_2d/routes, or a .yaml path'),
        DeclareLaunchArgument('record', default_value='', description='Record a new route to this .yaml (instead of patrolling)'),
        DeclareLaunchArgument('loops', default_value='-1', description='Override the route file: 0 = forever, -1 = use the file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='aze_core_navigation_2d', executable='patrol.py', name='patrol', output='screen', emulate_tty=True,
             parameters=[{'route': LaunchConfiguration('route'), 'record': LaunchConfiguration('record'),
                          'loops': LaunchConfiguration('loops'), 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
