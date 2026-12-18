"""Camera extension: room with ArUco markers in the corners + Waffle with RGB camera + Nav2
+ aruco_localizer node.

Like random_spawn.launch.py (random pose, no initial pose for AMCL, same
parameters from config/amcl_global.yaml), but:
  - world worlds/room_aruco.sdf (same room, higher walls and 4 corner markers;
    the world is still named "room", so run_trials works unchanged);
  - robot urdf/waffle_camera.sdf.xacro (standard Waffle + RGB camera);
  - a second ros_gz_bridge for /camera/image_raw and /camera/camera_info;
  - the aruco_localizer node (use_aruco:=false not to start it,
    aruco_mode:=monitor to make it only observe without correcting AMCL).
"""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_localizer.map_utils import random_free_pose


def deep_update(base, changes):
    """Merges 'changes' into 'base', also inside nested blocks."""
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_update(base[key], value)
        else:
            base[key] = value


def merged_params(default_file, override_file):
    with open(default_file) as f:
        params = yaml.safe_load(f)
    with open(override_file) as f:
        deep_update(params, yaml.safe_load(f))
    out = tempfile.NamedTemporaryFile('w', prefix='nav2_params_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def launch_setup(context):
    pkg = get_package_share_directory('robot_localizer')
    map_yaml = os.path.join(pkg, 'maps', 'room.yaml')
    params_file = merged_params(
        os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml'),
        os.path.join(pkg, 'config', 'amcl_global.yaml'))

    if LaunchConfiguration('random').perform(context) == 'true':
        x, y, yaw = random_free_pose(map_yaml)
    else:
        x = float(LaunchConfiguration('x').perform(context))
        y = float(LaunchConfiguration('y').perform(context))
        yaw = float(LaunchConfiguration('yaw').perform(context))

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'world': os.path.join(pkg, 'worlds', 'room_aruco.sdf'),
            'robot_sdf': os.path.join(pkg, 'urdf', 'waffle_camera.sdf.xacro'),
            'map': map_yaml,
            'params_file': params_file,
            'x_pose': f'{x:.3f}',
            'y_pose': f'{y:.3f}',
            'yaw': f'{yaw:.3f}',
            'headless': LaunchConfiguration('headless').perform(context),
        }.items())

    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'aruco_camera_bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    actions = [
        LogInfo(msg=f'[robot_localizer] True spawn pose: x={x:.2f} m, y={y:.2f} m, '
                    f'yaw={math.degrees(yaw):.0f} deg'),
        nav2, camera_bridge]
    if LaunchConfiguration('use_aruco').perform(context) == 'true':
        actions.append(Node(
            package='robot_localizer', executable='aruco_localizer', name='aruco_localizer',
            parameters=[{'use_sim_time': True,
                         'mode': LaunchConfiguration('aruco_mode').perform(context)}],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('random', default_value='true',
                              description='true = random pose, false = use x, y, yaw'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('use_aruco', default_value='true',
                              description='true = start aruco_localizer'),
        DeclareLaunchArgument('aruco_mode', default_value='tiebreak',
                              description='tiebreak = corrects AMCL, monitor = log only'),
        OpaqueFunction(function=launch_setup),
    ])
