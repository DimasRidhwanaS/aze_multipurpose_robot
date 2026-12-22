"""Show the wheeled_biped base on its own.

ros2 launch aze_models description.launch.py            # robot_state_publisher + RViz
ros2 launch aze_models description.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    base_dir = os.path.join(get_package_share_directory('aze_models'), 'base', 'wheeled_biped')
    xacro_file = os.path.join(base_dir, 'urdf', 'wheeled_biped.urdf.xacro')
    rviz_file = os.path.join(base_dir, 'rviz', 'wheeled_biped.rviz')

    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])
