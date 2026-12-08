"""Pure-numpy analysis helpers for the read-only Depth observation tool (no ROS imports, unit-testable).

All points are expected in the robot body frame `base_footprint` (z = height above the floor, x forward, y left).
Everything here is OBSERVATION ONLY. Class labels are heuristics for the operator, not safety decisions.
"""
import math
import numpy as np

RANGE_BINS = (0.2, 0.5, 1.0, 1.5, 2.0, 2.5)
HEIGHT_BINS = (0.025, 0.10, 0.20, 0.35)


def fit_floor_plane(points, x_range=(0.4, 1.6), y_abs=0.35, z_window=0.12, iterations=3):
    """Robustly fit z = a*x + b*y + c to floor-like points ahead of the robot.

    Returns dict(a,b,c,n,pitch_deg,roll_deg,z_at_1m) or None. For a correct camera extrinsic on a flat floor:
    c ~ 0, a ~ 0, b ~ 0 (z_at_1m ~ 0). A non-zero c/pitch means the camera TF (height/pitch) is off by that much.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    m = (p[:, 0] >= x_range[0]) & (p[:, 0] <= x_range[1]) & (np.abs(p[:, 1]) <= y_abs) & (np.abs(p[:, 2]) <= z_window)
    q = p[m]
    if len(q) < 50:
        return None
    a = b = c = 0.0
    for _ in range(iterations):
        A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
        coef, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
        a, b, c = (float(v) for v in coef)
        res = q[:, 2] - A @ coef
        keep = np.abs(res) <= max(0.01, 2.0 * float(np.median(np.abs(res))))
        if keep.sum() < 50:
            break
        q = q[keep]
    return {'a': a, 'b': b, 'c': c, 'n': int(len(q)), 'pitch_deg': math.degrees(math.atan(a)),
            'roll_deg': math.degrees(math.atan(b)), 'z_at_1m': a * 1.0 + c}


def histogram(points, bins_range=RANGE_BINS, bins_height=HEIGHT_BINS):
    """Counts of marked points by horizontal range and by height band (body frame)."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(p) == 0:
        return {'range': {}, 'height': {}}
    r = np.hypot(p[:, 0], p[:, 1])
    rc = {f'{bins_range[i]}-{bins_range[i+1]}m': int(((r >= bins_range[i]) & (r < bins_range[i + 1])).sum())
          for i in range(len(bins_range) - 1)}
    hc = {f'{bins_height[i]}-{bins_height[i+1]}m': int(((p[:, 2] >= bins_height[i]) & (p[:, 2] < bins_height[i + 1])).sum())
          for i in range(len(bins_height) - 1)}
    return {'range': rc, 'height': hc}


def cluster_grid(points, cell=0.06, min_points=4):
    """Connected clusters on a coarse XY grid (8-neighbour). Returns list of dicts sorted by distance."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(p) == 0:
        return []
    keys = np.floor(p[:, :2] / cell).astype(int)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    seen, out = set(), []
    for start in cells:
        if start in seen:
            continue
        stack, members = [start], []
        seen.add(start)
        while stack:
            cx, cy = stack.pop()
            members += cells[(cx, cy)]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cx + dx, cy + dy)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        if len(members) < min_points:
            continue
        q = p[members]
        out.append({'n': int(len(q)), 'x': float(q[:, 0].mean()), 'y': float(q[:, 1].mean()),
                    'range_min': float(np.hypot(q[:, 0], q[:, 1]).min()),
                    'z_min': float(q[:, 2].min()), 'z_max': float(q[:, 2].max()),
                    'extent_x': float(np.ptp(q[:, 0])), 'extent_y': float(np.ptp(q[:, 1]))})
    return sorted(out, key=lambda c: c['range_min'])


def classify(cluster):
    """Operator hint ONLY (heuristic, UNVERIFIED on the real robot). Returns one label.

    floor_suspect  : low and flat (z_max < 0.06) - likely floor/threshold false positive or extrinsic error
    leg_like       : thin footprint (< 0.12 m) and tall (z_max >= 0.20) - chair/table leg
    low_bar_like   : elongated (>= 0.20 m) and entirely low (z_max < 0.20) - caster base / stretcher
    overhang_like  : starts high (z_min >= 0.15) - table underside / shelf edge
    other
    """
    w = max(cluster['extent_x'], cluster['extent_y'])
    if cluster['z_max'] < 0.06:
        return 'floor_suspect'
    if cluster['z_min'] >= 0.15:
        return 'overhang_like'
    if w < 0.12 and cluster['z_max'] >= 0.20:
        return 'leg_like'
    if w >= 0.20 and cluster['z_max'] < 0.20:
        return 'low_bar_like'
    return 'other'


def forward_sector_min(points, half_width=0.25, x_min=0.0, x_max=3.0):
    """Nearest forward distance (x) of points within |y| <= half_width; None if empty."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(p) == 0:
        return None
    m = (p[:, 0] >= x_min) & (p[:, 0] <= x_max) & (np.abs(p[:, 1]) <= half_width)
    return float(p[m, 0].min()) if m.any() else None


def costmap_forward_min(data, width, height, resolution, origin_x, origin_y, robot_x, robot_y, robot_yaw,
                        threshold=99, half_width=0.25, max_ahead=3.0):
    """Nearest cell with cost >= threshold ahead of the robot (robot-frame x), from a row-major OccupancyGrid.

    threshold 99 = lethal; use e.g. 50 for 'inflated or lethal'. Returns distance along the robot x axis or None.
    """
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    ys, xs = np.where(g >= threshold)
    if len(xs) == 0:
        return None
    wx = origin_x + (xs + 0.5) * resolution
    wy = origin_y + (ys + 0.5) * resolution
    dx, dy = wx - robot_x, wy - robot_y
    c, s = math.cos(-robot_yaw), math.sin(-robot_yaw)
    rx, ry = dx * c - dy * s, dx * s + dy * c
    m = (rx >= 0.0) & (rx <= max_ahead) & (np.abs(ry) <= half_width)
    return float(rx[m].min()) if m.any() else None
