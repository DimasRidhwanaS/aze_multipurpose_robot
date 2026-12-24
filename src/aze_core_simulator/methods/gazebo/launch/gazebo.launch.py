"""Gazebo method: start Gazebo Harmonic, spawn the robot from /robot_description, bridge the topics.

Used for driving, sensors, localization and navigation. The robot description must be built
with sim:=gazebo (legs fixed, support balls, DiffDrive): aze_interface main.launch.py
use_sim:=true does that and also starts robot_state_publisher, whose /robot_description
the spawn reads.

    ros2 launch aze_core_simulator sim.launch.py simulator:=gazebo world:=flat gui:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = os.path.join(get_package_share_directory('aze_core_simulator'), 'methods', 'gazebo')
    world = LaunchConfiguration('world').perform(context)
    world_file = world if world.endswith('.sdf') else os.path.join(share, 'worlds', f'{world}.sdf')
    if not os.path.isfile(world_file):
        raise RuntimeError(f'world not found: {world_file}')
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    gz_args = f"-r -v 1 {'' if gui else '-s '}{world_file}"

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description',
                       '-name', LaunchConfiguration('name').perform(context),
                       '-x', LaunchConfiguration('x').perform(context),
                       '-y', LaunchConfiguration('y').perform(context),
                       '-z', LaunchConfiguration('z').perform(context),
                       '-Y', LaunchConfiguration('yaw').perform(context)],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': os.path.join(share, 'config', 'gz_bridge.yaml'), 'use_sim_time': True}],
            output='screen',
        ),
    ]


def generate_launch_description():
    # lets Gazebo resolve package://aze_robot_model/... mesh paths
    models_share = os.path.dirname(get_package_share_directory('aze_robot_model'))
    return LaunchDescription([
        # Gazebo talks to itself on localhost only, so a network change (Wi-Fi, USB tethering)
        # mid-run doesn't cut the bridge off from the simulator.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_share),
        DeclareLaunchArgument('world', default_value='flat', description='World name in aze_core_simulator/worlds, or a path to an .sdf'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('name', default_value='aze_robot', description='Model name in Gazebo'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.01', description='Spawn height of base_footprint (wheels just above the floor)'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
