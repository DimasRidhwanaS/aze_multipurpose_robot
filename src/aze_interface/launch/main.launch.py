"""Start the whole Aze robot with one file.

    ros2 launch aze_interface main.launch.py
    ros2 launch aze_interface main.launch.py robot:=aze_balance_robot lidar:=2d camera:=false
    ros2 launch aze_interface main.launch.py use_sim:=true                      (Gazebo)
    ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco    (MuJoCo)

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
    ('use_sim', 'false', 'Run in a simulator instead of on the real robot'),
    ('simulator', 'gazebo', 'Simulator, used with use_sim:=true: gazebo (driving, sensors, navigation) | mujoco (leg control)'),
    ('world', 'flat', 'Gazebo world (aze_simulator/methods/gazebo/worlds), used with simulator:=gazebo'),
    ('test_stand', 'false', 'MuJoCo: body fixed in the air, wheels free (bench test of the legs)'),
    ('sim_gui', 'true', 'Open the simulator window (Gazebo or MuJoCo viewer), used with use_sim:=true'),
    ('use_sim_time', 'false', 'Use the simulator clock (always on with use_sim:=true)'),
    ('rviz', 'true', 'Open RViz'),
    ('joint_states', 'true', 'Publish the standing pose when no simulator or robot does (ignored with use_sim:=true)'),
]


def robot_description(context):
    robot = LaunchConfiguration('robot').perform(context)
    path = os.path.join(get_package_share_directory('aze_models'), 'urdf', f'{robot}.urdf.xacro')
    if not os.path.isfile(path):
        raise RuntimeError(f"robot '{robot}' not found: no {path}")
    mappings = {k: LaunchConfiguration(k).perform(context) for k in ('lidar', 'camera')}
    if LaunchConfiguration('use_sim').perform(context) == 'true':
        simulator = LaunchConfiguration('simulator').perform(context)
        mappings['sim'] = simulator
        if simulator == 'mujoco':
            # where aze_simulator's MuJoCo launch writes the model; the hardware plugin loads it
            mappings['mujoco_model'] = os.path.expanduser(f'~/.ros/aze_simulator/mujoco/{robot}.xml')
            mappings['sim_headless'] = str(LaunchConfiguration('sim_gui').perform(context) != 'true').lower()
    return xacro.process_file(path, mappings=mappings).toxml()


def launch_setup(context):
    use_sim = LaunchConfiguration('use_sim').perform(context) == 'true'
    simulator = LaunchConfiguration('simulator').perform(context)
    # the simulator provides the clock and joint states
    sim_drives = use_sim
    use_sim_time = sim_drives or LaunchConfiguration('use_sim_time').perform(context) == 'true'
    rviz_file = os.path.join(get_package_share_directory('aze_interface'), 'rviz', 'main.rviz')
    actions = []
    if use_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_simulator'), 'launch', 'sim.launch.py')),
            launch_arguments={'simulator': LaunchConfiguration('simulator').perform(context),
                              'world': LaunchConfiguration('world').perform(context),
                              'gui': LaunchConfiguration('sim_gui').perform(context),
                              'test_stand': LaunchConfiguration('test_stand').perform(context),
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
            # in sim the simulator publishes the joint states
            condition=IfCondition(str(LaunchConfiguration('joint_states').perform(context) == 'true' and not sim_drives).lower()),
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
