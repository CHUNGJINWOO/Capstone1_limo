"""Real saved-map helpers (ROS map_server convention). READ-ONLY: the source map files are never written.

Frame definition used everywhere in this folder:
  * `map` frame = the SLAM frame of the saved map (slam_toolbox session of run_010, saved as map_002).
  * Map YAML origin = (x, y, yaw) of the LOWER-LEFT corner of pixel (row=H-1, col=0), resolution in m/cell.
  * Image row 0 is the TOP of the map (y max). PGM values: 0 occupied, 254 free, 205 unknown (trinary).
  * RMF coordinates == map coordinates (identity transform, no rotation, no translation).
"""
import math
import os
import re
import numpy as np

FREE, OCC, UNKNOWN = 254, 0, 205


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    m = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', data)
    if not m:
        raise ValueError('not a binary PGM (P5)')
    w, h, mx = int(m.group(1)), int(m.group(2)), int(m.group(3))
    if mx > 255:
        raise ValueError('only 8-bit PGM supported')
    return np.frombuffer(data[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w)


def read_yaml_simple(path):
    d = {}
    for line in open(path):
        if ':' in line and not line.strip().startswith('#'):
            k, v = line.split(':', 1)
            d[k.strip()] = v.strip()
    origin = [float(x) for x in d['origin'].strip('[]').split(',')]
    return {'image': d['image'], 'resolution': float(d['resolution']), 'origin': origin,
            'negate': int(d.get('negate', 0)), 'occupied_thresh': float(d['occupied_thresh']),
            'free_thresh': float(d['free_thresh'])}


class SavedMap:
    def __init__(self, yaml_path):
        self.yaml_path = os.path.abspath(yaml_path)
        y = read_yaml_simple(yaml_path)
        self.res = y['resolution']
        self.ox, self.oy, self.oyaw = y['origin']
        if abs(self.oyaw) > 1e-9:
            raise ValueError('map origin yaw != 0: rotated maps are not supported (would need an explicit transform)')
        self.img = read_pgm(os.path.join(os.path.dirname(self.yaml_path), y['image']))
        self.h, self.w = self.img.shape
        self.free = self.img == FREE
        self.occ = self.img == OCC
        self.unknown = self.img == UNKNOWN

    # --- pixel <-> map (cell centres)
    def pixel_to_map(self, row, col):
        return (self.ox + (col + 0.5) * self.res, self.oy + (self.h - row - 0.5) * self.res)

    def map_to_pixel(self, x, y):
        return (self.h - 1 - int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res)))

    def map_to_pixel_f(self, x, y):
        """continuous pixel coordinates (col, row) for drawing; cell centres at +0.5"""
        return ((x - self.ox) / self.res, self.h - (y - self.oy) / self.res)

    def in_bounds(self, row, col):
        return 0 <= row < self.h and 0 <= col < self.w

    def is_free_at(self, x, y):
        r, c = self.map_to_pixel(x, y)
        return self.in_bounds(r, c) and bool(self.free[r, c])

    def extent_m(self):
        return (self.ox, self.oy, self.ox + self.w * self.res, self.oy + self.h * self.res)


def obstacle_mask(m, unknown_open_cells=5):
    """Obstacle cells = occupied + the CORE of unknown regions.

    Unknown strips thinner than `unknown_open_cells` cells (25 cm at 5 cm/cell) are scan-ray speckle inside explored space
    (seen next to the robot start cell) and are NOT treated as obstacles; large unknown regions (outside the explored area)
    stay obstacles, so no corridor is ever added into unexplored space. Set unknown_open_cells=0 to treat ALL unknown as obstacle.
    """
    import cv2
    unk = m.unknown.astype(np.uint8)
    if unknown_open_cells and unknown_open_cells > 1:
        k = cv2.getStructuringElement(cv2.MORPH_RECT, (unknown_open_cells, unknown_open_cells))
        unk = cv2.morphologyEx(unk, cv2.MORPH_OPEN, k)
    return m.occ | (unk > 0)


def clearance_map(m, unknown_open_cells=5):
    """Distance (m) from each cell centre to the nearest obstacle cell (see obstacle_mask)."""
    import cv2
    src = np.where(obstacle_mask(m, unknown_open_cells), 0, 255).astype(np.uint8)       # zero = obstacle
    return cv2.distanceTransform(src, cv2.DIST_L2, 5).astype(np.float64) * m.res


def roundtrip_errors(m, samples=20000, seed=0):
    """pixel -> map -> pixel exactness and map -> pixel -> map error bound (<= res*sqrt(2)/2 expected)."""
    rng = np.random.default_rng(seed)
    bad = 0
    for _ in range(samples):
        r, c = int(rng.integers(0, m.h)), int(rng.integers(0, m.w))
        x, y = m.pixel_to_map(r, c)
        if m.map_to_pixel(x, y) != (r, c):
            bad += 1
    max_err = 0.0
    for _ in range(samples):
        x = rng.uniform(m.ox, m.ox + m.w * m.res - 1e-9)
        y = rng.uniform(m.oy, m.oy + m.h * m.res - 1e-9)
        r, c = m.map_to_pixel(x, y)
        x2, y2 = m.pixel_to_map(r, c)
        max_err = max(max_err, math.hypot(x - x2, y - y2))
    return {'pixel_roundtrip_mismatches': bad, 'samples': samples, 'max_map_to_pixel_to_map_error_m': max_err,
            'bound_m': m.res * math.sqrt(2) / 2}
