"""Avvia stanza + TurtleBot3 in posa casuale + Nav2 (senza posa iniziale per AMCL)."""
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

CLEARANCE = 0.35  # distanza minima [m] da muri e ostacoli


def load_map(yaml_path):
    """Legge la mappa PGM (P5) e i suoi metadati."""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    with open(pgm_path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:  # magic, larghezza, altezza, maxval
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
    """Sceglie una posa casuale in una cella libera, lontana dagli ostacoli."""
    meta, w, h, px = load_map(yaml_path)
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    r = int(math.ceil(CLEARANCE / res))
    for _ in range(10000):
        col, row = random.randrange(r, w - r), random.randrange(r, h - r)
        window = [px[(row + dr) * w + col + dc]
                  for dr in range(-r, r + 1) for dc in range(-r, r + 1)
                  if dr * dr + dc * dc <= r * r]
        if min(window) > 250:  # tutte celle libere (bianche)
            x = ox + (col + 0.5) * res
            y = oy + (h - row - 0.5) * res  # la riga 0 e' in alto
            return x, y, random.uniform(-math.pi, math.pi)
    raise RuntimeError('Nessuna posa libera trovata nella mappa')


def deep_update(base, changes):
    """Unisce 'changes' dentro 'base' anche nei sotto-blocchi: cosi' si puo' cambiare
    un solo valore di un blocco annidato (es. general_goal_checker) senza perdere
    gli altri (plugin, stateful...)."""
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_update(base[key], value)
        else:
            base[key] = value


def merged_params(default_file, override_file):
    """Parametri di default di Nav2 + le nostre modifiche, scritti in un file temporaneo."""
    with open(default_file) as f:
        params = yaml.safe_load(f)
    with open(override_file) as f:
        overrides = yaml.safe_load(f)
    deep_update(params, overrides)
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

    msg = f'[robot_localizer] Posa reale di spawn: x={x:.2f} m, y={y:.2f} m, yaw={math.degrees(yaw):.0f} deg'
    return [LogInfo(msg=msg), nav2]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('random', default_value='true',
                              description='true = posa casuale, false = usa x, y, yaw'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('headless', default_value='False'),
        OpaqueFunction(function=launch_setup),
    ])
