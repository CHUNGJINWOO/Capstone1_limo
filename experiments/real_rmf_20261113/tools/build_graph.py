#!/usr/bin/env python3
"""Generate the real-LIMO Open-RMF navigation graph from the saved SLAM map (map_002). READ-ONLY on the map files.

Rules (each is checked again by validate_graph.py):
  * RMF coordinates == map coordinates (identity transform). No rotation, no translation, no Gazebo transform.
  * A waypoint sits only on a FREE cell with clearance >= --wp-clear to every obstacle (occupied, or the core of a large unknown region).
  * A lane connects two waypoints only if the straight segment stays on FREE cells with clearance >= --lane-clear everywhere
    (sampled every 1 cm). Lanes are bidirectional (the adapter uses add_bidir_lane).
  * Only the largest connected component is kept. Areas that cannot be connected safely are simply not in the graph.
  * No charger/POI is invented: the physical charger position is unknown (field confirmation needed).
Usage: python3 build_graph.py --map <map_002.yaml> --out-dir <dir> [--spacing 0.8]
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_tools as mt
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from limo_rmf_real import map_identity as mi


def sha256(path):
    h = hashlib.sha256()
    h.update(open(path, 'rb').read())
    return h.hexdigest()


def seg_min_clearance(m, D, p, q, step=0.01):
    """Minimum clearance along segment p->q, or None if any sample is outside the map or on a non-free cell."""
    n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / step) + 1)
    lo = float('inf')
    for i in range(n + 1):
        t = i / n
        x, y = p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t
        r, c = m.map_to_pixel(x, y)
        if not m.in_bounds(r, c) or not m.free[r, c]:
            return None
        lo = min(lo, D[r, c])
    return lo


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--spacing', type=float, default=0.8, help='waypoint grid spacing [m]')
    ap.add_argument('--wp-clear', type=float, default=0.50, help='min clearance at a waypoint [m] (footprint 0.25 + margin)')
    ap.add_argument('--lane-clear', type=float, default=0.42, help='min clearance along a lane [m]')
    ap.add_argument('--max-lane', type=float, default=1.25, help='max lane length [m]')
    ap.add_argument('--unknown-open', type=int, default=5, help='unknown strips thinner than this many cells are speckle')
    a = ap.parse_args()

    m = mt.SavedMap(a.map)
    D = mt.clearance_map(m, a.unknown_open)
    import cv2
    ok = ((D >= a.lane_clear) & m.free).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(ok, connectivity=8)
    main_label = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    corridor = lab == main_label

    # candidate waypoints on a regular grid anchored at the map origin (deterministic)
    cand = []
    x0 = math.ceil((m.ox + 0.3) / a.spacing) * a.spacing
    y0 = math.ceil((m.oy + 0.3) / a.spacing) * a.spacing
    x = x0
    while x < m.ox + m.w * m.res - 0.3:
        y = y0
        while y < m.oy + m.h * m.res - 0.3:
            r, c = m.map_to_pixel(x, y)
            if m.in_bounds(r, c) and m.free[r, c] and corridor[r, c] and D[r, c] >= a.wp_clear:
                # snap to the CENTRE of the chosen cell: grid points that fall exactly on a cell border would otherwise map to a
                # different cell after rounding (found by validate_graph.py: wp_008 clearance 0.45 < 0.50)
                cx, cy = m.pixel_to_map(r, c)
                cand.append((round(cx, 4), round(cy, 4)))
            y += a.spacing
        x += a.spacing

    # lanes between nearby candidates
    lanes = []
    for i in range(len(cand)):
        for j in range(i + 1, len(cand)):
            d = math.hypot(cand[i][0] - cand[j][0], cand[i][1] - cand[j][1])
            if d <= a.max_lane:
                lo = seg_min_clearance(m, D, cand[i], cand[j])
                if lo is not None and lo >= a.lane_clear:
                    lanes.append((i, j, d, lo))

    # keep the largest connected component of the graph
    parent = list(range(len(cand)))

    def find(u):
        while parent[u] != u:
            parent[u] = parent[parent[u]]
            u = parent[u]
        return u
    for i, j, _, _ in lanes:
        parent[find(i)] = find(j)
    comp = {}
    for i in range(len(cand)):
        comp.setdefault(find(i), []).append(i)
    keep = set(max(comp.values(), key=len))
    order = sorted(keep, key=lambda i: (cand[i][0], cand[i][1]))
    new_idx = {old: k for k, old in enumerate(order)}
    names = {old: f'wp_{k + 1:03d}' for old, k in new_idx.items()}
    wps = [{'name': names[o], 'rmf': [cand[o][0], cand[o][1]]} for o in order]
    ln = [[names[i], names[j]] for i, j, _, _ in lanes if i in keep and j in keep]
    # Open-RMF's FleetUpdateHandle::add_robot throws (C++ std::runtime_error) unless the graph has >= 1 CHARGING waypoint (found by the
    # offline registration test). The physical charger position is UNKNOWN, so the waypoint nearest to the recorded robot start pose is
    # flagged as a PLACEHOLDER charger. The read-only profile never docks or plans a charge (no tasks are accepted).
    ph = min(wps, key=lambda w: math.hypot(w['rmf'][0], w['rmf'][1]))
    ph['charger'] = True
    dropped = len(cand) - len(keep)

    os.makedirs(a.out_dir, exist_ok=True)
    img_sha = sha256(os.path.join(os.path.dirname(m.yaml_path), 'map_002.pgm'))
    ident, _ = mi.signature_from_pgm(os.path.join(os.path.dirname(m.yaml_path), 'map_002.pgm'), 'map_002@run_010')
    cfg = {
        'fleet_name': 'limo_fleet', 'robot_name': 'ROBOT_USER', 'mission_robot_id': 'ROBOT_USER',
        'map_name': 'real_map002',
        'profile': 'real_readonly',
        'read_only': True,
        'nav2_map_yaml': m.yaml_path,
        'transform_rmf_from_nav2': {'rotation_rad': 0.0, 'translation': [0.0, 0.0]},
        'traits': {'linear': [0.15, 0.15], 'angular': [0.5, 0.5], 'footprint_radius': 0.25, 'vicinity_radius': 0.5},
        'waypoints': wps, 'lanes': ln,
        'arrival_speed_mps': 0.15, 'position_report_hz': 2.0, 'initial_waypoint_snap_m': 0.6,
        'skip_start_waypoint_m': 0.15, 'merge_waypoint_distance_m': 0.3,
        'expected_map': {'resolution': m.res, 'origin': [m.ox, m.oy], 'width': m.w, 'height': m.h,
                         'pgm_sha256': img_sha, 'origin_tol_m': m.res / 2 + 1e-6,
                         'content_sha256': ident['content_sha256'], 'map_id': ident['map_id'], 'shape': ident['shape'],
                         'localization_required': 'operator confirmation bound to agent boot_id (frame_guard.py)'},
        'charger_placeholder': {'waypoint': ph['name'], 'unverified': True,
                                'reason': 'RMF requires one charging waypoint; real charger position unknown (nearest waypoint to the recorded robot start (0,0)); no docking is performed'},
        'generator': {'script': 'build_graph.py', 'spacing': a.spacing, 'wp_clear': a.wp_clear, 'lane_clear': a.lane_clear,
                      'max_lane': a.max_lane, 'unknown_open_cells': a.unknown_open,
                      'note': 'no charger/POI invented; physical charger position needs field confirmation'},
    }
    cfg_path = os.path.join(a.out_dir, 'fleet_real.json')
    json.dump(cfg, open(cfg_path, 'w'), indent=1)
    print(f'candidates {len(cand)}  kept {len(wps)} (dropped {dropped} disconnected)  lanes {len(ln)}  -> {cfg_path}')

    # overlay PNG
    base = np.full((m.h, m.w, 3), 205, np.uint8)
    base[m.free] = (255, 255, 255)
    base[m.occ] = (0, 0, 0)
    clr = (D >= a.lane_clear) & m.free
    base[clr & ~((D >= a.wp_clear))] = (225, 240, 255)
    s = 4
    img = cv2.resize(base, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
    pos = {w['name']: w['rmf'] for w in wps}
    for u, v in ln:
        p, q = m.map_to_pixel_f(*pos[u]), m.map_to_pixel_f(*pos[v])
        cv2.line(img, (int(p[0] * s), int(p[1] * s)), (int(q[0] * s), int(q[1] * s)), (200, 100, 0), 1)
    for w in wps:
        p = m.map_to_pixel_f(*w['rmf'])
        cv2.circle(img, (int(p[0] * s), int(p[1] * s)), 4, (0, 140, 0), -1)
    o = m.map_to_pixel_f(0.0, 0.0)
    cv2.drawMarker(img, (int(o[0] * s), int(o[1] * s)), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
    cv2.putText(img, 'red cross = map origin (0,0) = robot start of that session; green = waypoint; blue = lane', (6, 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(a.out_dir, 'graph_overlay.png'), img)


if __name__ == '__main__':
    main()
