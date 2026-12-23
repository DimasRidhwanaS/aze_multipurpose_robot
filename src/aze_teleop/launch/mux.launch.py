"""Command mux: manual driving (/cmd_vel_teleop) overrides Nav2 (/cmd_vel_nav) -> cmd_vel_out.

    ros2 launch aze_teleop mux.launch.py cmd_vel_out:=/cmd_vel_request use_sim_time:=true

Normally started by aze_interface main.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_teleop'), 'config', 'teleop.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default),
        DeclareLaunchArgument('cmd_vel_out', default_value='/cmd_vel_request', description='Where the winning commands go'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[LaunchConfiguration('params_file'), {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=[('cmd_vel_out', LaunchConfiguration('cmd_vel_out'))]),
    ])
