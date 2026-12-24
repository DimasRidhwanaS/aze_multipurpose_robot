"""Start the robot's features (jump, balance, ...) from config/<robot>/features.yaml.

    ros2 launch aze_interface features.launch.py
    ros2 launch aze_interface features.launch.py only:=jump use_sim_time:=true

Normally included by main.launch.py (use_features:=true). Each feature is a package from its
own repo (aze.repos); see features.yaml for the launch contract. Features that are enabled but
not built are skipped with a message, so the rest of the robot still starts.
"""
import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    robot = get('robot')
    folder = os.path.join(get_package_share_directory('aze_interface'), 'config', robot)
    path = os.path.join(folder, 'features.yaml')
    if not os.path.isfile(path):
        return [LogInfo(msg=f"[features] robot '{robot}' has no features.yaml: no features started")]
    with open(path) as f:
        features = (yaml.safe_load(f) or {}).get('features') or {}
    only = [n for n in get('only').replace(',', ' ').split() if n]
    unknown = set(only) - set(features)
    if unknown:
        raise RuntimeError(f"[features] not in {path}: {', '.join(sorted(unknown))}")

    actions = []
    for name, feat in features.items():
        if only and name not in only:
            continue
        if not only and not feat.get('enabled', True):
            actions.append(LogInfo(msg=f'[features] {name}: disabled in features.yaml'))
            continue
        package = feat['package']
        try:
            share = get_package_share_directory(package)
        except PackageNotFoundError:
            actions.append(LogInfo(msg=f'[features] {name}: skipped, package {package} not built '
                                       f'(vcs import src < aze.repos, then colcon build)'))
            continue
        entry = os.path.join(share, 'launch', f'{package}.launch.py')
        if not os.path.isfile(entry):
            actions.append(LogInfo(msg=f'[features] {name}: skipped, {package} has no launch/{package}.launch.py'))
            continue
        params = os.path.join(folder, feat['params']) if feat.get('params') else ''
        if params and not os.path.isfile(params):
            params = ''
        actions.append(LogInfo(msg=f"[features] {name}: starting {package}" + (f' with {os.path.basename(params)}' if params else '')))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(entry),
            launch_arguments={'params_file': params, 'use_sim_time': get('use_sim_time'), 'robot': robot}.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='aze_robot_wheel_biped', description='Robot: a folder in aze_interface/config/'),
        DeclareLaunchArgument('only', default_value='', description='Start just these features (e.g. jump or "jump balance"), enabled or not'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
