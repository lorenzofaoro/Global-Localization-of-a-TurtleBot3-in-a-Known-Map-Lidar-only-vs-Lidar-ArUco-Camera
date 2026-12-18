"""Functions to read the map and pick free poses (used by the automatic benchmark)."""
import math
import os
import random

import yaml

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
    return meta, w, h, data[pos + 1:pos + 1 + w * h]


def random_free_pose(yaml_path, clearance=CLEARANCE):
    """Random pose (x, y, yaw) in a free cell, at least `clearance` away from obstacles."""
    meta, w, h, px = load_map(yaml_path)
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    r = int(math.ceil(clearance / res))
    for _ in range(10000):
        col, row = random.randrange(r, w - r), random.randrange(r, h - r)
        window = [px[(row + dr) * w + col + dc]
                  for dr in range(-r, r + 1) for dc in range(-r, r + 1)
                  if dr * dr + dc * dc <= r * r]
        if min(window) > 250:
            return (ox + (col + 0.5) * res, oy + (h - row - 0.5) * res,
                    random.uniform(-math.pi, math.pi))
    raise RuntimeError('No free pose found in the map')
