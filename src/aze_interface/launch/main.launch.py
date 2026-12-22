"""Start the whole Aze robot with one file.

    ros2 launch aze_interface main.launch.py
    ros2 launch aze_interface main.launch.py robot:=aze_balance_robot lidar:=2d camera:=false

What runs now (step 7): the robot description (robot_state_publisher), standing-pose joint
states, and RViz. Later steps add, behind their own on/off arguments: the simulator
(use_sim), the hardware link, localization, navigation, jump and balance.

Robots live in aze_models/urdf/<robot>.urdf.xacro.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import xacro


ARGS = [
    ('robot', 'aze_balance_robot', 'Robot to start: a file in aze_models/urdf/ (without .urdf.xacro)'),
    ('lidar', '3d', 'Lidar fitted: 3d | 2d | none'),
    ('camera', 'true', 'Front camera fitted: true | false'),
    ('use_sim_time', 'false', 'Use the simulator clock'),
    ('rviz', 'true', 'Open RViz'),
    ('joint_states', 'true', 'Publish the standing pose (turn off once the simulator or robot publishes joint states)'),
]


def robot_description(context):
    robot = LaunchConfiguration('robot').perform(context)
    path = os.path.join(get_package_share_directory('aze_models'), 'urdf', f'{robot}.urdf.xacro')
    if not os.path.isfile(path):
        raise RuntimeError(f"robot '{robot}' not found: no {path}")
    mappings = {k: LaunchConfiguration(k).perform(context) for k in ('lidar', 'camera')}
    return xacro.process_file(path, mappings=mappings).toxml()


def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    rviz_file = os.path.join(get_package_share_directory('aze_interface'), 'rviz', 'main.rviz')
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description(context), 'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('joint_states')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS]
        + [OpaqueFunction(function=launch_setup)]
    )
