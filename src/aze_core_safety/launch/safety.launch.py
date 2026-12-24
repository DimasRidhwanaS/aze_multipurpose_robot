"""Safety in front of the wheels: collision monitor + safety gate (e-stop, timeout).

    ros2 launch aze_core_safety safety.launch.py lidar:=3d use_sim_time:=true

Command senders (Nav2, teleop) publish on /cmd_vel_request; only the gate writes /cmd_vel.
    ros2 topic pub --once /e_stop std_msgs/msg/Bool "{data: true}" --qos-durability transient_local
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SOURCES = {'3d': 'lidar_3d', '2d': 'lidar_2d'}


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    with open(get('params_file')) as f:
        params = yaml.safe_load(f)
    common = {'use_sim_time': get('use_sim_time') == 'true'}
    lidar = get('lidar')
    actions = []
    monitor = lidar in SOURCES
    if monitor:
        params['collision_monitor']['ros__parameters']['observation_sources'] = [SOURCES[lidar]]
    else:
        actions.append(LogInfo(msg='[safety] no lidar: collision monitor off, e-stop and timeout only'))
    out = tempfile.NamedTemporaryFile('w', prefix='aze_core_safety_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, out)
    out.close()

    gate_in = '/cmd_vel_monitored' if monitor else params['collision_monitor']['ros__parameters']['cmd_vel_in_topic']
    # respawn: if the gate dies, nothing stops the wheels' last command
    actions.append(Node(package='aze_core_safety', executable='safety_gate.py', name='safety_gate', output='screen',
                        parameters=[out.name, common], respawn=True, respawn_delay=0.5,
                        remappings=[('cmd_vel_in', gate_in), ('cmd_vel_out', '/cmd_vel')]))
    if monitor:
        actions += [
            Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                 output='screen', parameters=[out.name, common]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_safety',
                 output='screen', parameters=[out.name, common]),
        ]
    return actions


def generate_launch_description():
    default = os.path.join(get_package_share_directory('aze_core_safety'), 'config', 'safety.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default, description='Safety parameters'),
        DeclareLaunchArgument('lidar', default_value='3d', description='Lidar for the collision monitor: 3d | 2d | none'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
