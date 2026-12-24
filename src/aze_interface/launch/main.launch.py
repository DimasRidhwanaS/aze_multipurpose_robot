"""Start the whole Aze robot with one file.

    ros2 launch aze_interface main.launch.py
    ros2 launch aze_interface main.launch.py lidar:=2d camera:=false
    ros2 launch aze_interface main.launch.py use_sim:=true                      (Gazebo)
    ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco    (MuJoCo)

Each robot has a config folder, aze_interface/config/<robot>/:
    common.yaml     what is fitted (urdf, lidar, camera, stand height), frame names
    hardware.yaml       ros2_control controllers (MuJoCo)
    esp32.yaml          the real robot's ESP32 link: serial port, topic relays (hardware.launch.py)
    localization.yaml   odom EKF, AMCL (aze_core_localization_2d)
    navigation.yaml     Nav2 (aze_core_navigation_2d)
    safety.yaml         collision monitor, e-stop, command timeout (aze_core_safety)
    teleop.yaml         command mux (manual overrides Nav2), joystick mapping (aze_teleop)
    features.yaml       which features to start (features.launch.py)
    <feature>.yaml      each feature's parameters (jump.yaml, balance.yaml), from the feature repos
Launch arguments override common.yaml; an empty argument means "use the config".

What runs now: the robot description (robot_state_publisher), RViz, and with use_sim:=true
Gazebo (driving, sensors) or MuJoCo (legs, ros2_control). Without a simulator, the real robot
(use_hardware): the ESP32 link via hardware.launch.py, or with use_hardware:=false the
standing-pose joint states. Localization (use_localization): the odom EKF (odom -> base_footprint) and,
when there is a map and a lidar, AMCL (map -> odom); with slam:=true, SLAM Toolbox builds the map
instead (save it with nav2_map_server map_saver_cli, load it later with map:=). Navigation (use_navigation): Nav2, when
AMCL runs; send goals with RViz "2D Goal Pose".
Command path (Gazebo or the real robot):
    Nav2 /cmd_vel_nav, manual /cmd_vel_teleop -> twist_mux (use_teleop; manual wins)
    -> /cmd_vel_request -> safety (use_safety: collision monitor, e-stop, timeout) -> /cmd_vel
Drive by hand: keyboard:=true (Drive window: hold W A S D / arrows), or ros2 run aze_teleop drive.py.
In MuJoCo too while balancing (no safety layer there: no lidar).
All commands are geometry_msgs/TwistStamped. Off in MuJoCo, which has no /cmd_vel.
Features (use_features): jump, balance, ... from their own repos, via features.launch.py.
Later steps add the real sensor drivers.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import xacro


ARGS = [
    ('robot', 'aze_robot_wheel_biped', 'Robot to start: a folder in aze_interface/config/'),
    ('lidar', '', 'Lidar fitted: 3d | 2d | none (default: config/<robot>/common.yaml)'),
    ('camera', '', 'Front camera fitted: true | false (default: config/<robot>/common.yaml)'),
    ('stand_h', '', 'Standing hip height above the wheel axle, m (default: config/<robot>/common.yaml)'),
    ('use_sim', 'false', 'Run in a simulator instead of on the real robot'),
    ('simulator', 'gazebo', 'Simulator, used with use_sim:=true: gazebo (driving, sensors, navigation) | mujoco (leg control)'),
    ('gazebo_pose', 'low', 'Gazebo: legs locked low (folded, body near the floor) | stand (standing height)'),
    ('world', 'flat', 'Gazebo world (aze_core_simulator/methods/gazebo/worlds), used with simulator:=gazebo'),
    ('drop_objects', '0', 'MuJoCo: add N pyramids to drop on the robot (ros2 run aze_core_simulator drop_objects.py)'),
    ('drop_shape', 'pyramid', 'MuJoCo: shape of the droppable objects: pyramid | box'),
    ('drop_mass', '0.15', 'MuJoCo: kg per droppable object'),
    ('balance', 'true', "MuJoCo: run the robot's brain controller (config/<robot>/common.yaml brain:), e.g. balance"),
    ('test_stand', 'false', 'MuJoCo: body fixed in the air, wheels free (bench test of the legs)'),
    ('sim_gui', 'true', 'Open the simulator window (Gazebo or MuJoCo viewer), used with use_sim:=true'),
    ('use_localization', 'true', 'Run localization (aze_core_localization_2d): odom EKF, and AMCL when there is a map'),
    ('use_navigation', 'true', 'Run navigation (aze_core_navigation_2d): Nav2, needs AMCL (a map and a lidar)'),
    ('use_safety', 'true', 'Collision monitor, e-stop and command timeout in front of /cmd_vel (aze_core_safety)'),
    ('use_teleop', 'true', 'Command mux: manual driving on /cmd_vel_teleop overrides Nav2 (aze_teleop)'),
    ('keyboard', 'false', 'Open the Drive window: hold W A S D / arrow keys to drive (aze_teleop drive.py)'),
    ('joystick', 'false', 'Start the gamepad driver (hold LB and use the sticks)'),
    ('use_features', 'true', 'Start the features in config/<robot>/features.yaml (features.launch.py)'),
    ('route', '', 'Patrol this route once Nav2 is up (name in aze_core_navigation_2d/routes, or a .yaml path)'),
    ('slam', 'false', 'Build a new map with SLAM Toolbox instead of loading one (AMCL). Nav2 runs on the growing map'),
    ('map', '', 'Map yaml for AMCL (default in Gazebo: the world\'s map in aze_core_simulator/methods/gazebo/maps)'),
    ('use_hardware', 'false', 'Without a simulator: connect the real robot (hardware.launch.py, ESP32 via micro-ROS). Not tested yet: no ESP32'),
    ('device', '', 'ESP32 serial port (default: config/<robot>/esp32.yaml)'),
    ('use_sim_time', 'false', 'Use the simulator clock (always on with use_sim:=true)'),
    ('rviz', 'true', 'Open RViz'),
    ('joint_states', 'true', 'Publish the standing pose when no simulator or robot does (ignored with use_sim:=true)'),
]


def arg(context, name):
    return LaunchConfiguration(name).perform(context)


def load_config(context):
    """The robot's config folder and its common.yaml, with launch-argument overrides applied."""
    robot = arg(context, 'robot')
    folder = os.path.join(get_package_share_directory('aze_interface'), 'config', robot)
    common_file = os.path.join(folder, 'common.yaml')
    if not os.path.isfile(common_file):
        raise RuntimeError(f"robot '{robot}' has no config: no {common_file}")
    with open(common_file) as f:
        common = yaml.safe_load(f)
    desc = common['description']
    for key in ('lidar', 'camera', 'stand_h'):
        if arg(context, key) != '':
            desc[key] = arg(context, key)
    return robot, folder, common


def robot_description(context, robot, common):
    desc = common['description']
    path = os.path.join(get_package_share_directory('aze_robot_model'), 'urdf', f"{desc['urdf']}.urdf.xacro")
    if not os.path.isfile(path):
        raise RuntimeError(f"urdf '{desc['urdf']}' (config/{robot}/common.yaml) not found: no {path}")
    mappings = {'lidar': str(desc['lidar']),
                'camera': str(desc['camera']).lower(),
                'stand_h': str(desc['stand_h'])}
    if arg(context, 'use_sim') == 'true':
        simulator = arg(context, 'simulator')
        mappings['sim'] = simulator
        if simulator == 'gazebo':
            pose = arg(context, 'gazebo_pose')
            if pose not in ('low', 'stand'):
                raise RuntimeError(f"gazebo_pose must be low or stand, not '{pose}'")
            if pose == 'low':
                mappings['stand_h'] = str(desc.get('low_h', desc['stand_h']))
        if simulator == 'mujoco':
            # where aze_core_simulator's MuJoCo launch writes the model; the hardware plugin loads it
            mappings['mujoco_model'] = os.path.expanduser(f'~/.ros/aze_core_simulator/mujoco/{robot}.xml')
            mappings['sim_headless'] = str(arg(context, 'sim_gui') != 'true').lower()
    return xacro.process_file(path, mappings=mappings).toxml()


def find_map(context):
    """map:= if given, else in Gazebo the world's map (made by world_to_map.py), else none."""
    if arg(context, 'map'):
        return os.path.expanduser(arg(context, 'map'))
    if arg(context, 'use_sim') == 'true' and arg(context, 'simulator') == 'gazebo':
        path = os.path.join(get_package_share_directory('aze_core_simulator'), 'methods', 'gazebo', 'maps',
                            f"{arg(context, 'world')}.yaml")
        if os.path.isfile(path):
            return path
    return ''


def launch_setup(context):
    robot, folder, common = load_config(context)
    use_sim = arg(context, 'use_sim') == 'true'
    # in a simulator, the simulator provides the clock and the joint states
    use_sim_time = use_sim or arg(context, 'use_sim_time') == 'true'
    rviz_file = os.path.join(get_package_share_directory('aze_interface'), 'rviz', 'main.rviz')

    actions = []
    if use_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_core_simulator'), 'launch', 'sim.launch.py')),
            launch_arguments={'simulator': arg(context, 'simulator'),
                              'world': arg(context, 'world'),
                              'gui': arg(context, 'sim_gui'),
                              'test_stand': arg(context, 'test_stand'),
                              'balance': arg(context, 'balance'),
                              'drop_objects': arg(context, 'drop_objects'),
                              'drop_shape': arg(context, 'drop_shape'),
                              'drop_mass': arg(context, 'drop_mass'),
                              'controllers': os.path.join(folder, 'hardware.yaml'),
                              'name': robot}.items(),
        ))
    hardware = not use_sim and arg(context, 'use_hardware') == 'true'
    if hardware:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_interface'), 'launch', 'hardware.launch.py')),
            launch_arguments={'robot': robot, 'device': arg(context, 'device')}.items(),
        ))
    # safety sits between every command sender and the wheels (Gazebo or the real robot)
    lidar = str(common['description']['lidar'])
    # MuJoCo drives too when the balance controller runs (it listens on /cmd_vel). No lidar
    # there, so no safety layer; the balance controller stops by itself after cmd_vel_timeout
    mujoco_drives = (use_sim and arg(context, 'simulator') == 'mujoco' and arg(context, 'balance') == 'true'
                     and arg(context, 'test_stand') != 'true')
    drives = (use_sim and arg(context, 'simulator') == 'gazebo') or hardware or mujoco_drives
    safety = arg(context, 'use_safety') == 'true' and drives and not mujoco_drives
    teleop = arg(context, 'use_teleop') == 'true' and drives
    mux_out = '/cmd_vel_request' if safety else '/cmd_vel'
    cmd_topic = '/cmd_vel_nav' if teleop else mux_out      # where Nav2 sends its commands
    if teleop:
        share = get_package_share_directory('aze_teleop')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mux.launch.py')),
            launch_arguments={'params_file': os.path.join(folder, 'teleop.yaml'), 'cmd_vel_out': mux_out,
                              'use_sim_time': str(use_sim_time).lower()}.items(),
        ))
        if arg(context, 'keyboard') == 'true':
            actions.append(Node(package='aze_teleop', executable='drive.py', output='screen'))
        if arg(context, 'joystick') == 'true':
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'joystick.launch.py')),
                launch_arguments={'params_file': os.path.join(folder, 'teleop.yaml'),
                                  'use_sim_time': str(use_sim_time).lower()}.items(),
            ))
    if safety:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_core_safety'), 'launch', 'safety.launch.py')),
            launch_arguments={'params_file': os.path.join(folder, 'safety.yaml'), 'lidar': lidar,
                              'use_sim_time': str(use_sim_time).lower()}.items(),
        ))
    fixed_frame = common['frames']['base']
    mujoco = use_sim and arg(context, 'simulator') == 'mujoco'
    if mujoco and arg(context, 'use_localization') == 'true':
        # MuJoCo is for leg control: no wheel odometry or lidar there, so nothing to localize with
        actions.append(LogInfo(msg='Localization and navigation off in MuJoCo (leg control only).'))
    elif not use_sim and not hardware and arg(context, 'use_localization') == 'true':
        actions.append(LogInfo(msg='Localization and navigation off: no simulator or robot (use_sim:=true or use_hardware:=true).'))
    elif arg(context, 'use_localization') == 'true':
        has_lidar = lidar in ('3d', '2d')
        slam = arg(context, 'slam') == 'true' and has_lidar
        map_file = '' if slam else find_map(context)
        amcl = bool(map_file) and has_lidar
        if arg(context, 'slam') == 'true' and not has_lidar:
            actions.append(LogInfo(msg='SLAM off: needs a lidar.'))
        if slam:
            actions.append(LogInfo(msg='SLAM: building a map. Save it with: '
                                       'ros2 run nav2_map_server map_saver_cli -f ~/aze_maps/<name>'))
        elif not amcl:
            actions.append(LogInfo(msg='AMCL off: needs a map (map:=...) and a lidar. Running the odom EKF only.'))
        global_method = 'slam_toolbox' if slam else 'amcl' if amcl else 'none'
        # odom exists only when wheel odometry comes in: from Gazebo or the real robot
        if global_method != 'none':
            fixed_frame = common['frames']['map']
        elif use_sim or hardware:
            fixed_frame = common['frames']['odom']
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_core_localization_2d'), 'launch', 'localization.launch.py')),
            launch_arguments={'params_file': os.path.join(folder, 'localization.yaml'),
                              'global_method': global_method,
                              'map': map_file, 'lidar': lidar,
                              'use_sim_time': str(use_sim_time).lower()}.items(),
        ))
        if arg(context, 'use_navigation') == 'true':
            if global_method != 'none':
                actions.append(IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_core_navigation_2d'), 'launch', 'navigation.launch.py')),
                    launch_arguments={'params_file': os.path.join(folder, 'navigation.yaml'), 'lidar': lidar,
                                      'cmd_vel_topic': cmd_topic,
                                      'use_sim_time': str(use_sim_time).lower()}.items(),
                ))
                if arg(context, 'route'):
                    actions.append(IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_core_navigation_2d'), 'launch', 'patrol.launch.py')),
                        launch_arguments={'route': arg(context, 'route'),
                                          'use_sim_time': str(use_sim_time).lower()}.items(),
                    ))
            else:
                actions.append(LogInfo(msg='Navigation off: needs AMCL (a map and a lidar) or SLAM.'))
    if arg(context, 'use_features') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('aze_interface'), 'launch', 'features.launch.py')),
            launch_arguments={'robot': robot, 'use_sim_time': str(use_sim_time).lower()}.items(),
        ))
    return actions + [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description(context, robot, common),
                         'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[{'use_sim_time': use_sim_time}],
            # the standing pose, only when nothing else publishes joint states
            condition=IfCondition(str(arg(context, 'joint_states') == 'true' and not use_sim and not hardware).lower()),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file, '-f', fixed_frame],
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
