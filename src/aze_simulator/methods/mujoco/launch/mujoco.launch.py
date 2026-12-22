"""MuJoCo method: build the MuJoCo model from /robot_description and open the viewer.

Used for leg, balance and jump control: the legs are real five-bars here (loops closed).
Step 9b: viewer only. Motors unpowered by default, so the legs fold and the robot falls,
like the real one switched off. hold_legs:=true makes the hips hold the standing pose
(it still tips over: nothing balances it yet). ros2_control comes in step 9c.

Normally started by aze_interface main.launch.py use_sim:=true simulator:=mujoco, which
also starts robot_state_publisher. The model is written to ~/.ros/aze_simulator/mujoco/.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    name = LaunchConfiguration('name').perform(context)
    out = os.path.expanduser(f'~/.ros/aze_simulator/mujoco/{name}.xml')
    args = ['--out', out, '--name', name]
    if LaunchConfiguration('hold_legs').perform(context) == 'true':
        args.append('--hold-legs')
    if LaunchConfiguration('gui').perform(context) == 'true':
        args.append('--view')
    return [Node(package='aze_simulator', executable='mujoco_model.py', arguments=args, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the MuJoCo viewer'),
        DeclareLaunchArgument('name', default_value='aze_robot', description='Model name'),
        DeclareLaunchArgument('hold_legs', default_value='false',
                              description='Hip motors hold the standing pose (default: unpowered)'),
        # accepted so sim.launch.py can pass the same arguments to every method; not used yet
        DeclareLaunchArgument('world', default_value='flat'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
