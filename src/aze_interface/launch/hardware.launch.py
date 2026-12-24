"""Connect the real robot: micro-ROS agent for the ESP32, plus topic relays.

    ros2 launch aze_interface hardware.launch.py
    ros2 launch aze_interface hardware.launch.py device:=/dev/ttyACM0

Normally included by main.launch.py when use_sim:=false. Settings are in
config/<robot>/esp32.yaml: the serial port, and the relays that copy the firmware's topics to
the names the rest of the stack uses (/odom, /imu/data, /joint_states, /cmd_vel).

If the ESP32 isn't plugged in, the agent waits and retries; the rest of the robot still starts.
Status: written, NOT tested yet (no ESP32). main.launch.py has use_hardware off by default.
"""
import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    robot = get('robot')
    path = os.path.join(get_package_share_directory('aze_interface'), 'config', robot, 'esp32.yaml')
    if not os.path.isfile(path):
        return [LogInfo(msg=f"[hardware] robot '{robot}' has no esp32.yaml: nothing to connect")]
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    actions = []

    agent = cfg.get('micro_ros_agent') or {}
    device = get('device') or agent.get('device', '/dev/ttyUSB0')
    baud = get('baudrate') or str(agent.get('baudrate', 115200))
    built = False
    if get('use_agent') != 'true':
        actions.append(LogInfo(msg='[hardware] micro-ROS agent off (use_agent:=false)'))
    else:
        try:
            get_package_share_directory('micro_ros_agent')
            built = True
        except PackageNotFoundError:
            built = False
            actions.append(LogInfo(msg='[hardware] WARNING: micro_ros_agent not built, no ESP32 link '
                                       '(vcs import src < aze.repos, then colcon build)'))
    if get('use_agent') == 'true' and built:
        if not os.path.exists(device):
            actions.append(LogInfo(msg=f'[hardware] ESP32 not found at {device}: the agent retries until it is plugged in'))
        actions.append(Node(
            package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent', output='screen',
            arguments=[agent.get('transport', 'serial'), '--dev', device, '-b', baud, '-v', str(agent.get('verbosity', 4))],
            respawn=True, respawn_delay=2.0,
        ))

    try:
        get_package_share_directory('topic_tools')
        relays = cfg.get('relays') or []
    except PackageNotFoundError:
        relays = []
        actions.append(LogInfo(msg='[hardware] WARNING: topic_tools not installed, no relays (sudo apt install ros-jazzy-topic-tools)'))
    for r in relays:
        src, dst = r['from'], r['to']
        if src == dst:
            continue
        name = 'relay' + dst.replace('/', '_')
        actions.append(Node(package='topic_tools', executable='relay', name=name, output='screen',
                            arguments=[src, dst], parameters=[{'lazy': False}]))
    actions.append(LogInfo(msg=f"[hardware] ESP32 on {device} at {baud} baud, {len(relays)} relays"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='aze_robot_wheel_biped', description='Robot: a folder in aze_interface/config/'),
        DeclareLaunchArgument('device', default_value='', description='Serial port (default: esp32.yaml)'),
        DeclareLaunchArgument('baudrate', default_value='', description='Baud rate (default: esp32.yaml)'),
        DeclareLaunchArgument('use_agent', default_value='true', description='Start the micro-ROS agent (false: relays only)'),
        OpaqueFunction(function=launch_setup),
    ])
