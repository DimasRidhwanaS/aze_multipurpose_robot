"""Show the robot_wheel_biped base on its own.

ros2 launch aze_robot_model description.launch.py            # robot_state_publisher + RViz
ros2 launch aze_robot_model description.launch.py rviz:=false
ros2 launch aze_robot_model description.launch.py gui:=true   # joint sliders

All joints at 0 = standing pose. Note: the sliders move each joint on its own, so they
can pull the five-bar apart (front shin end leaves the wheel). That's expected: the loop
is only closed in the simulator and on the real robot.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    base_dir = os.path.join(get_package_share_directory('aze_robot_model'), 'base', 'robot_wheel_biped')
    xacro_file = os.path.join(base_dir, 'urdf', 'robot_wheel_biped.urdf.xacro')
    rviz_file = os.path.join(base_dir, 'rviz', 'robot_wheel_biped.rviz')

    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('gui', default_value='false', description='Joint sliders'),

        # publishes 0 for every moving joint = standing pose
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=UnlessCondition(gui),
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(gui),
        ),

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
