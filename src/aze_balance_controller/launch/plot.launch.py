"""Live plot of the balance controller: one window, tilt / speed / wheel torque stacked.

    ros2 launch aze_balance_controller plot.launch.py
Same as: ros2 run aze_balance_controller plot.py (see there for what each graph shows).
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='aze_balance_controller', executable='plot.py', output='screen'),
    ])
