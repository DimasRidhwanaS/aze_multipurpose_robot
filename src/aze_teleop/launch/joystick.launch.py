"""Drive with a gamepad: hold LB (deadman) and use the sticks. Overrides Nav2 while held.

    ros2 launch aze_teleop joystick.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_teleop'), 'config', 'teleop.yaml')
    params = [LaunchConfiguration('params_file'), {'use_sim_time': LaunchConfiguration('use_sim_time')}]
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='joy', executable='joy_node', name='joy_node', parameters=params),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node', parameters=params,
             remappings=[('cmd_vel', '/cmd_vel_teleop')]),
    ])
