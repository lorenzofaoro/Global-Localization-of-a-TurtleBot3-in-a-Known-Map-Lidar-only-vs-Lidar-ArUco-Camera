"""Starts the room + TurtleBot3 at a random pose + Nav2 (no initial pose for AMCL)."""
import math
import os
import random
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

CLEARANCE = 0.35  # minimum distance [m] from walls and obstacles


def load_map(yaml_path):
    """Reads the PGM (P5) map and its metadata."""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    with open(pgm_path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:  # magic, width, height, maxval
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    w, h = int(tokens[1]), int(tokens[2])
    pixels = data[pos + 1:pos + 1 + w * h]
    return meta, w, h, pixels


def random_free_pose(yaml_path):
    """Picks a random pose in a free cell, away from obstacles."""
    meta, w, h, px = load_map(yaml_path)
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    r = int(math.ceil(CLEARANCE / res))
    for _ in range(10000):
        col, row = random.randrange(r, w - r), random.randrange(r, h - r)
        window = [px[(row + dr) * w + col + dc]
                  for dr in range(-r, r + 1) for dc in range(-r, r + 1)
                  if dr * dr + dc * dc <= r * r]
        if min(window) > 250:  # all free (white) cells
            x = ox + (col + 0.5) * res
            y = oy + (h - row - 0.5) * res  # row 0 is at the top
            return x, y, random.uniform(-math.pi, math.pi)
    raise RuntimeError('No free pose found in the map')


def merged_params(default_file, override_file):
    """Nav2 default parameters + our changes, written to a temporary file."""
    with open(default_file) as f:
        params = yaml.safe_load(f)
    with open(override_file) as f:
        overrides = yaml.safe_load(f)
    for node, section in overrides.items():
        params.setdefault(node, {}).setdefault('ros__parameters', {}).update(
            section['ros__parameters'])
    out = tempfile.NamedTemporaryFile('w', prefix='nav2_params_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def launch_setup(context):
    pkg = get_package_share_directory('robot_localizer')
    map_yaml = os.path.join(pkg, 'maps', 'room.yaml')
    world = os.path.join(pkg, 'worlds', 'room.sdf')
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
            get_package_share_directory('nav2_bringup'),
            'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'world': world,
            'map': map_yaml,
            'params_file': params_file,
            'x_pose': f'{x:.3f}',
            'y_pose': f'{y:.3f}',
            'yaw': f'{yaw:.3f}',
            'headless': LaunchConfiguration('headless').perform(context),
        }.items())

    msg = f'[robot_localizer] True spawn pose: x={x:.2f} m, y={y:.2f} m, yaw={math.degrees(yaw):.0f} deg'
    return [LogInfo(msg=msg), nav2]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('random', default_value='true',
                              description='true = random pose, false = use x, y, yaw'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('headless', default_value='False'),
        OpaqueFunction(function=launch_setup),
    ])
