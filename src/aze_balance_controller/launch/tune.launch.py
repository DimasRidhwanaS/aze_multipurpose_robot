"""Balance tuner: a slider window for every live gain (tuner.py) and the live plot window (plot.py).

    ros2 launch aze_balance_controller tune.launch.py            # sliders + plots
    ros2 launch aze_balance_controller tune.launch.py plots:=false

Moving a slider (or typing a value + Enter) changes the gain at once, no relaunch; refused
values are shown with the reason. Slider values are not saved: "Copy YAML" copies them, paste
into aze_interface/config/<robot>/hardware.yaml.
Score a gain set with: ros2 run aze_balance_controller balance_test.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = os.path.join(get_package_share_directory('aze_balance_controller'), 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('plots', default_value='true', description='Also open the live plot window'),
        Node(package='aze_balance_controller', executable='tuner.py', output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, 'plot.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('plots'))),
    ])
