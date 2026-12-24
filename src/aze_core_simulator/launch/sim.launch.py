"""Start a simulator. Picks a method from aze_core_simulator/methods/:

    gazebo   driving, sensors, localization, navigation (legs fixed)
    mujoco   leg, balance and jump control (closed five-bar legs)

    ros2 launch aze_core_simulator sim.launch.py simulator:=gazebo world:=flat

Normally started by aze_interface main.launch.py use_sim:=true simulator:=<method>.
Arguments other than simulator are passed on to the method's launch file.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PASS_ON = ['world', 'gui', 'name', 'x', 'y', 'z', 'yaw', 'test_stand', 'controllers', 'balance', 'drop_objects', 'drop_shape', 'drop_mass']


def launch_setup(context):
    method = LaunchConfiguration('simulator').perform(context)
    path = os.path.join(get_package_share_directory('aze_core_simulator'), 'methods', method, 'launch', f'{method}.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError(f"simulator '{method}' not available: no {path}")
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={k: LaunchConfiguration(k) for k in PASS_ON}.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gazebo', description='gazebo | mujoco'),
        DeclareLaunchArgument('world', default_value='flat'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('name', default_value='aze_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.01'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('test_stand', default_value='false', description='MuJoCo: body fixed in the air'),
        DeclareLaunchArgument('balance', default_value='true', description='MuJoCo: run the balance controller'),
        DeclareLaunchArgument('drop_objects', default_value='0', description='MuJoCo: N droppable objects'),
        DeclareLaunchArgument('drop_shape', default_value='pyramid', description='MuJoCo: pyramid | box'),
        DeclareLaunchArgument('drop_mass', default_value='0.15', description='MuJoCo: kg per object'),
        DeclareLaunchArgument('controllers', default_value='', description='MuJoCo: ros2_control controllers yaml (default: the package one)'),
        OpaqueFunction(function=launch_setup),
    ])
