"""Start the whole Aze robot with one file.

    ros2 launch aze_interface main.launch.py
    ros2 launch aze_interface main.launch.py robot:=aze_balance_robot lidar:=2d camera:=false
    ros2 launch aze_interface main.launch.py use_sim:=true

What runs now: the robot description (robot_state_publisher), standing-pose joint states,
RViz, and with use_sim:=true Gazebo with the robot spawned in it (sim clock on).
Later steps add, behind their own on/off arguments: the hardware link, localization,
navigation, jump and balance.

Robots live in aze_models/urdf/<robot>.urdf.xacro.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import xacro


ARGS = [
    ('robot', 'aze_balance_robot', 'Robot to start: a file in aze_models/urdf/ (without .urdf.xacro)'),
    ('lidar', '3d', 'Lidar fitted: 3d | 2d | none'),
    ('camera', 'true', 'Front camera fitted: true | false'),
    ('use_sim', 'false', 'Run in Gazebo instead of on the real robot'),
    ('world', 'flat', 'Gazebo world (aze_simulator/worlds), used with use_sim:=true'),
    ('gz_gui', 'true', 'Open the Gazebo window, used with use_sim:=true'),
    ('use_sim_time', 'false', 'Use the simulator clock (always on with use_sim:=true)'),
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
    use_sim = LaunchConfiguration('use_sim').perform(context) == 'true'
    use_sim_time = use_sim or LaunchConfiguration('use_sim_time').perform(context) == 'true'
    rviz_file = os.path.join(get_package_share_directory('aze_interface'), 'rviz', 'main.rviz')
    actions = []
    if use_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_simulator'), 'launch', 'sim.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world').perform(context),
                              'gui': LaunchConfiguration('gz_gui').perform(context),
                              'name': LaunchConfiguration('robot').perform(context)}.items(),
        ))
    return actions + [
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
