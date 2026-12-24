"""MuJoCo method: leg, balance and jump control on the real five-bar legs.

  1. mujoco_model.py reads /robot_description (built with sim:=mujoco, so it has the
     <ros2_control> block) and writes the MuJoCo model, legs' loops closed.
  2. Then mujoco_ros2_control's ros2_control_node runs MuJoCo as the robot's hardware
     (viewer included, /clock published) and the controllers are started:
       joint_state_broadcaster   -> /joint_states
       imu_sensor_broadcaster    -> /imu_sensor_broadcaster/imu
       hip_position_controller   <- /hip_position_controller/commands   (4 hips, rad)
       <brain controller>        the robot's own controller (balance:=true), e.g. balance_controller
                                 <- /cmd_vel: keeps the wheeled biped upright and drives it
       wheel_effort_controller   <- /wheel_effort_controller/commands   (2 wheels, N m; loaded but
                                    inactive while the brain drives, since both drive the wheels)

The brain is the robot's own package (its own repo, pulled in by aze.repos). This package does not
know any robot: what to start comes from the robot's common.yaml, next to its controllers file:
    brain:
      package: aze_robot_wheel_biped
      mujoco:
        controller: balance_controller           # spawned with balance:=true
        defaults: config/balance_controller.yaml # in the brain's share, loaded before hardware.yaml
        after_start: start_low.py                # run once it is up (puts the robot on the floor)
No brain, or its package not built: the plain controllers run and the robot just lies there.

Normally started by aze_interface main.launch.py use_sim:=true simulator:=mujoco, which
starts robot_state_publisher and passes the model path to the xacro (mujoco_model) so
the hardware plugin finds it. The model is written to ~/.ros/aze_core_simulator/mujoco/<name>.xml.
"""
import os

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = ['joint_state_broadcaster', 'imu_sensor_broadcaster', 'hip_position_controller']


def model_path(name):
    return os.path.expanduser(f'~/.ros/aze_core_simulator/mujoco/{name}.xml')


def launch_setup(context):
    name = LaunchConfiguration('name').perform(context)
    # the robot's controllers (aze_interface/config/<robot>/hardware.yaml, passed by main.launch.py),
    # or this package's default set
    config = LaunchConfiguration('controllers').perform(context) or os.path.join(
        get_package_share_directory('aze_core_simulator'), 'methods', 'mujoco', 'config', 'ros2_controllers.yaml')

    # model settings from the robot's controllers file (section mujoco_model)
    settings = yaml.safe_load(open(config)) or {}
    model_cfg = (settings.get('mujoco_model') or {}).get('ros__parameters', {})
    build_model = Node(package='aze_core_simulator', executable='mujoco_model.py',
                       arguments=['--out', model_path(name), '--name', name]
                       + sum((['--' + k.replace('_', '-'), str(model_cfg[k])] for k in ('hip_kp', 'hip_kv', 'hip_damping')
                              if k in model_cfg), [])
                       + (['--test-stand'] if LaunchConfiguration('test_stand').perform(context) == 'true' else [])
                       + ['--drop-objects', LaunchConfiguration('drop_objects').perform(context),
                          '--drop-shape', LaunchConfiguration('drop_shape').perform(context),
                          '--drop-mass', LaunchConfiguration('drop_mass').perform(context)],
                       output='screen')

    test_stand = LaunchConfiguration('test_stand').perform(context) == 'true'
    want_brain = LaunchConfiguration('balance').perform(context) == 'true' and not test_stand
    brain, notes = find_brain(config) if want_brain else (None, [])

    # the brain's defaults first, so the robot's file only needs what it changes
    ros2_control = Node(package='mujoco_ros2_control', executable='ros2_control_node',
                        parameters=([brain['defaults']] if brain and brain['defaults'] else []) + [config, {'use_sim_time': True}],
                        output='screen', emulate_tty=True, on_exit=Shutdown())
    spawn = lambda names, extra=(): Node(
        package='controller_manager', executable='spawner',
        arguments=names + ['--param-file', config, '--controller-manager-timeout', '60', *extra],
        parameters=[{'use_sim_time': True}], output='screen')
    if not brain:
        spawner = spawn(CONTROLLERS + ['wheel_effort_controller'])
        return notes + [build_model,
                        RegisterEventHandler(OnProcessExit(target_action=build_model, on_exit=[ros2_control, spawner]))]

    controller = brain['controller']
    ctrl_cfg = (settings.get(controller) or {}).get('ros__parameters', {})
    # with legs.enabled the brain's controller drives the hips too: hip_position_controller waits
    legs = bool((ctrl_cfg.get('legs') or {}).get('enabled', False))
    active = [c for c in CONTROLLERS if not (legs and c == 'hip_position_controller')]
    spawner = spawn(active + [controller])
    spare = spawn(['wheel_effort_controller'] + (['hip_position_controller'] if legs else []), ['--inactive'])
    msg = (f'Robot starts OFF, resting on its feet. Switch on: '
           f'ros2 service call /{controller}/power std_srvs/srv/SetBool "{{data: true}}"'
           if not ctrl_cfg.get('start_powered', True) else f'{controller} up ({brain["package"]})')
    after = [LogInfo(msg=msg)]
    if brain['after_start']:
        # the robot has fallen over while everything started: the brain puts it back (e.g. start_low.py)
        after.append(Node(package=brain['package'], executable=brain['after_start'], output='screen'))
    return notes + [build_model,
                    RegisterEventHandler(OnProcessExit(target_action=build_model, on_exit=[ros2_control, spawner])),
                    RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[spare] + after))]


def find_brain(config):
    """The robot's brain for MuJoCo, from the common.yaml next to its controllers file.
    Returns (brain or None, log actions)."""
    common_file = os.path.join(os.path.dirname(config), 'common.yaml')
    common = {}
    if os.path.isfile(common_file):
        with open(common_file) as f:
            common = yaml.safe_load(f) or {}
    cfg = common.get('brain') or {}
    mujoco = cfg.get('mujoco') or {}
    if not cfg.get('package') or not mujoco.get('controller'):
        return None, [LogInfo(msg='[mujoco] robot has no brain for MuJoCo (common.yaml brain:): plain controllers only')]
    try:
        share = get_package_share_directory(cfg['package'])
    except PackageNotFoundError:
        return None, [LogInfo(msg=f"[mujoco] brain {cfg['package']} not built: plain controllers only "
                                  f"(vcs import src < aze.repos, then colcon build)")]
    defaults = os.path.join(share, mujoco['defaults']) if mujoco.get('defaults') else ''
    if defaults and not os.path.isfile(defaults):
        raise RuntimeError(f"brain defaults not found: {defaults} (common.yaml brain.mujoco.defaults)")
    return {'package': cfg['package'], 'controller': mujoco['controller'], 'defaults': defaults,
            'after_start': mujoco.get('after_start', '')}, []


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
                              description="Run the robot's brain controller (common.yaml brain:), not on the test stand"),
        # accepted so sim.launch.py can pass the same arguments to every method; not used here
        DeclareLaunchArgument('world', default_value='flat'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
