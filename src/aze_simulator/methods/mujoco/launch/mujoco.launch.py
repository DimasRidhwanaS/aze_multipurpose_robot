"""MuJoCo method: leg, balance and jump control on the real five-bar legs.

  1. mujoco_model.py reads /robot_description (built with sim:=mujoco, so it has the
     <ros2_control> block) and writes the MuJoCo model, legs' loops closed.
  2. Then mujoco_ros2_control's ros2_control_node runs MuJoCo as the robot's hardware
     (viewer included, /clock published) and the controllers are started:
       joint_state_broadcaster   -> /joint_states
       imu_sensor_broadcaster    -> /imu_sensor_broadcaster/imu
       hip_position_controller   <- /hip_position_controller/commands   (4 hips, rad)
       balance_controller        <- /cmd_vel   keeps the robot upright and drives it (balance:=true)
       wheel_effort_controller   <- /wheel_effort_controller/commands   (2 wheels, N m; loaded but
                                    inactive while balancing, since both drive the wheels)
     With balance on, the world is reset once the controllers are up, so the robot starts
     upright with the balance controller already running.

Normally started by aze_interface main.launch.py use_sim:=true simulator:=mujoco, which
starts robot_state_publisher and passes the model path to the xacro (mujoco_model) so
the hardware plugin finds it. The model is written to ~/.ros/aze_simulator/mujoco/<name>.xml.
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ['joint_state_broadcaster', 'imu_sensor_broadcaster', 'hip_position_controller']


def model_path(name):
    return os.path.expanduser(f'~/.ros/aze_simulator/mujoco/{name}.xml')


def launch_setup(context):
    name = LaunchConfiguration('name').perform(context)
    # the robot's controllers (aze_interface/config/<robot>/hardware.yaml, passed by main.launch.py),
    # or this package's default set
    config = LaunchConfiguration('controllers').perform(context) or os.path.join(
        get_package_share_directory('aze_simulator'), 'methods', 'mujoco', 'config', 'ros2_controllers.yaml')

    # model settings from the robot's controllers file (section mujoco_model), and whether the
    # balance controller drives the legs
    settings = yaml.safe_load(open(config)) or {}
    model_cfg = (settings.get('mujoco_model') or {}).get('ros__parameters', {})
    legs_cfg = ((settings.get('balance_controller') or {}).get('ros__parameters', {}).get('legs') or {})
    build_model = Node(package='aze_simulator', executable='mujoco_model.py',
                       arguments=['--out', model_path(name), '--name', name]
                       + sum((['--' + k.replace('_', '-'), str(model_cfg[k])] for k in ('hip_kp', 'hip_kv', 'hip_damping')
                              if k in model_cfg), [])
                       + (['--test-stand'] if LaunchConfiguration('test_stand').perform(context) == 'true' else [])
                       + ['--drop-objects', LaunchConfiguration('drop_objects').perform(context),
                          '--drop-shape', LaunchConfiguration('drop_shape').perform(context),
                          '--drop-mass', LaunchConfiguration('drop_mass').perform(context)],
                       output='screen')

    test_stand = LaunchConfiguration('test_stand').perform(context) == 'true'
    balance = LaunchConfiguration('balance').perform(context) == 'true' and not test_stand
    # balance_controller defaults first, so the robot's file only needs what it changes
    balance_defaults = os.path.join(get_package_share_directory('aze_balance_controller'),
                                    'config', 'balance_controller.yaml')
    ros2_control = Node(package='mujoco_ros2_control', executable='ros2_control_node',
                        parameters=[balance_defaults, config, {'use_sim_time': True}],
                        output='screen', emulate_tty=True, on_exit=Shutdown())
    spawn = lambda names, extra=(): Node(
        package='controller_manager', executable='spawner',
        arguments=names + ['--param-file', config, '--controller-manager-timeout', '60', *extra],
        parameters=[{'use_sim_time': True}], output='screen')
    if not balance:
        spawner = spawn(CONTROLLERS + ['wheel_effort_controller'])
        return [build_model,
                RegisterEventHandler(OnProcessExit(target_action=build_model, on_exit=[ros2_control, spawner]))]

    # with legs.enabled the balance controller drives the hips too: hip_position_controller waits
    legs = bool(legs_cfg.get('enabled', False))
    active = [c for c in CONTROLLERS if not (legs and c == 'hip_position_controller')]
    spawner = spawn(active + ['balance_controller'])
    spare = spawn(['wheel_effort_controller'] + (['hip_position_controller'] if legs else []), ['--inactive'])
    # the robot has fallen over while everything started: put it back upright on its legs
    # (crouched if it starts powered, folded onto its rest feet if it starts off)
    balance_cfg = (settings.get('balance_controller') or {}).get('ros__parameters', {})
    msg = ('Robot starts OFF, resting on its feet. Switch on: '
           'ros2 service call /balance_controller/power std_srvs/srv/SetBool "{data: true}"'
           if not balance_cfg.get('start_powered', True) else 'Balance controller up: standing the robot up, legs crouched')
    start = Node(package='aze_simulator', executable='start_low.py', output='screen')
    return [build_model,
            RegisterEventHandler(OnProcessExit(target_action=build_model, on_exit=[ros2_control, spawner])),
            RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[spare, LogInfo(msg=msg), start]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the MuJoCo viewer'),
        DeclareLaunchArgument('name', default_value='aze_robot', description='Model name'),
        DeclareLaunchArgument('controllers', default_value='',
                              description='ros2_control controllers yaml (default: methods/mujoco/config/ros2_controllers.yaml)'),
        DeclareLaunchArgument('test_stand', default_value='false',
                              description='Body fixed in the air, wheels free (bench test of the legs)'),
        DeclareLaunchArgument('drop_objects', default_value='0',
                              description='Add N droppable pyramids (drop them with drop_objects.py)'),
        DeclareLaunchArgument('drop_shape', default_value='pyramid', description='pyramid | box'),
        DeclareLaunchArgument('drop_mass', default_value='0.15', description='kg per droppable object'),
        DeclareLaunchArgument('balance', default_value='true',
                              description='Run the balance controller (not on the test stand)'),
        # accepted so sim.launch.py can pass the same arguments to every method; not used here
        DeclareLaunchArgument('world', default_value='flat'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
