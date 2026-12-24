"""odom_ekf method: robot_localization EKF, wheel odometry + IMU -> odom -> base_footprint.

    ros2 launch aze_core_localization_2d odom_ekf.launch.py params_file:=<yaml> use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_core_localization_2d'),
                           'methods', 'odom_ekf', 'config', 'ekf.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default,
                              description='Parameters with an ekf_filter_node section'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
    ])
