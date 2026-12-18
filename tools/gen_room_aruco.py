"""Generates room_aruco.sdf and aruco_markers.yaml from room.sdf.

It does not need to run on the robot PC: it is here to document how the markers
were built (for the report). Requires opencv-contrib (cv2.aruco).

Choices:
  - one ArUco DICT_4X4_50 marker for each corner of the outer walls (IDs 0..3);
  - each marker is on a flat panel placed diagonally across the corner,
    facing the centre of the room, so it is visible from most of the room;
  - the panel is ONLY visual (no collision) and lies entirely ABOVE the lidar
    plane (z = 0.15 m): the lidar does not see it, the map room.pgm stays identical;
  - the marker is drawn with small black boxes on a white panel instead of
    a texture: no image file and no risk of a mirrored texture;
  - the walls go from 0.5 to 0.8 m high to act as a backdrop for the panels
    (nothing changes for the 2D lidar).

Usage: python3 tools/gen_room_aruco.py worlds/room.sdf worlds/room_aruco.sdf config/aruco_markers.yaml
"""
import math
import re
import sys

import cv2

CELL = 0.05                 # side of one marker cell [m]
BITS = 4                    # DICT_4X4: inner 4x4 grid
BLACK = (BITS + 2) * CELL   # side of the black part (border included) = 0.30 m
PANEL = BLACK + 2 * CELL    # white panel with a 1-cell margin = 0.40 m
Z_CENTER = 0.42             # height of the marker centre [m] (panel 0.22-0.62)
WALL_H = 0.8
INNER = 3.0                 # inner faces of the walls at x, y = +-3.0 m
PANEL_T = 0.01              # panel thickness
CELL_T = 0.002              # black cell thickness
OVERLAP = 0.002             # black boxes overlap by 2 mm: no gaps between rows

# corner -> (ID, x sign, y sign)
CORNERS = {'NE': (0, 1, 1), 'NW': (1, -1, 1), 'SW': (2, -1, -1), 'SE': (3, 1, -1)}


def marker_bits(dictionary, marker_id):
    """(BITS+2)x(BITS+2) matrix with 1 = black cell, row 0 at the top."""
    if hasattr(cv2.aruco, 'generateImageMarker'):
        img = cv2.aruco.generateImageMarker(dictionary, marker_id, BITS + 2)
    else:
        img = cv2.aruco.drawMarker(dictionary, marker_id, BITS + 2)
    return (img < 128).astype(int)


def black_rects(bits):
    """Merges consecutive black cells of each row into rectangles: (row, col0, col1)."""
    rects = []
    for r, row in enumerate(bits):
        c = 0
        while c < len(row):
            if row[c]:
                c0 = c
                while c < len(row) and row[c]:
                    c += 1
                rects.append((r, c0, c - 1))
            else:
                c += 1
    return rects


def panel_model(name, x, y, yaw, bits):
    """Panel in its local frame: normal +x toward the room; for a viewer facing the
    marker, increasing columns = +y (right), increasing rows = -z (down)."""
    n = BITS + 2
    vis = [f'''        <visual name="white">
          <geometry><box><size>{PANEL_T} {PANEL:.3f} {PANEL:.3f}</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><emissive>0.5 0.5 0.5 1</emissive></material>
        </visual>''']
    for i, (r, c0, c1) in enumerate(black_rects(bits)):
        yc = ((c0 + c1) / 2 - (n - 1) / 2) * CELL
        zc = ((n - 1) / 2 - r) * CELL
        w = (c1 - c0 + 1) * CELL
        vis.append(f'''        <visual name="b{i}">
          <pose>{PANEL_T / 2 + CELL_T / 2:.4f} {yc:.4f} {zc:.4f} 0 0 0</pose>
          <geometry><box><size>{CELL_T} {w + OVERLAP:.4f} {CELL + OVERLAP:.4f}</size></box></geometry>
          <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material>
        </visual>''')
    return (f'''    <model name="{name}"><static>true</static>
      <pose>{x:.4f} {y:.4f} {Z_CENTER} 0 0 {yaw:.6f}</pose>
      <link name="link">
''' + '\n'.join(vis) + '''
      </link>
    </model>
''')


def main(src, dst, yaml_out):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    sdf = open(src).read()
    # higher outer walls (only as a backdrop for the markers)
    for wall in ('wall_n', 'wall_s', 'wall_e', 'wall_w'):
        block = re.search(rf'<link name="{wall}">.*?</link>', sdf, re.S).group(0)
        new = block.replace(' 0.25 0 0 0</pose>', f' {WALL_H / 2} 0 0 0</pose>')
        new = re.sub(r'<size>([\d.]+) ([\d.]+) 0\.5</size>', rf'<size>\1 \2 {WALL_H}</size>', new)
        sdf = sdf.replace(block, new)

    models, lines = [], []
    # panel centre: on the diagonal, half a chord from the corner (+ half thickness)
    d = PANEL / 2 + PANEL_T / 2
    for name, (mid, sx, sy) in CORNERS.items():
        nx, ny = -sx / math.sqrt(2), -sy / math.sqrt(2)   # normal toward the centre
        x, y = sx * INNER + d * nx, sy * INNER + d * ny
        yaw = math.atan2(ny, nx)
        models.append(panel_model(f'aruco_{mid}_{name}', x, y, yaw, marker_bits(dictionary, mid)))
        # pose of the MARKER CENTRE (front face of the black cells)
        off = PANEL_T / 2 + CELL_T
        lines.append(f'  {mid}: [{x + off * nx:.4f}, {y + off * ny:.4f}, {Z_CENTER}, {yaw:.6f}]  # {name}')

    sdf = sdf.replace('  </world>', ''.join(models) + '  </world>')
    open(dst, 'w').write(sdf)
    with open(yaml_out, 'w') as f:
        f.write('# ArUco markers in the corners (generated by gen_room_aruco.py).\n'
                '# id: [x, y, z, yaw] of the marker centre in the map; yaw = direction\n'
                '# of the marker normal (toward the room).\n'
                'dictionary: DICT_4X4_50\n'
                f'marker_length: {BLACK:.3f}   # side of the black part [m]\n'
                'markers:\n' + '\n'.join(lines) + '\n')


if __name__ == '__main__':
    main(*sys.argv[1:4])
