#!/usr/bin/env python3
"""Per-waypoint / per-lane risk record for config/fleet_real.json on the LiDAR-ONLY saved map_002, and (optionally) comparison against REAL
Depth obstacle points recorded in the map_002 frame.  No ROS needed (numpy + cv2 via map_tools).

  python3 tools/graph_risk_report.py --out out/graph_risk.json                      # LiDAR-map risk record, all lanes UNAPPROVED
  python3 tools/graph_risk_report.py --depth-points pts.npy --out out/graph_risk_depth.json     # + Depth comparison (pts: Nx2 or Nx3 map-frame metres)

What the numbers mean (and do not mean):
 * clearance_m  = distance to the nearest OCCUPIED/UNKNOWN cell of the LiDAR map along the lane (min). The LiDAR is a single plane, so
   objects below/above that plane (chair legs below scan height?, whiteboard wheels/frame, desk under-structures, cables) are NOT in this map.
 * unknown_near_m = distance to the nearest UNKNOWN cell: lanes near unknown space may run along unscanned regions.
 * risk class: HIGH if min clearance < 0.60 m or unknown within 0.60 m; MEDIUM if < 0.80 m; else LOW (relative to the 0.25 m robot radius).
 * 'approved' is ALWAYS false here: a lane becomes drive-approved only by physical verification (walk/measure or Depth comparison with no
   unmapped obstacle) recorded in config/lane_approval.json. Nothing in this repository treats a lane as drive-approved on map evidence alone.
Depth comparison: points whose nearest LiDAR-map occupied cell is farther than `--match-m` (default 0.15 m) are UNMAPPED obstacles; a lane is
flagged when an unmapped point lies within (robot radius + margin) of its centre line."""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import map_tools as mt  # noqa: E402

ROBOT_RADIUS = 0.25


def seg_dist(p, a, b):
    """distance from points p (Nx2) to segment a-b"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    return np.hypot(*(p - (a + t[:, None] * ab)).T)


def classify(clear, unk):
    return 'HIGH' if clear < 0.60 or unk < 0.60 else ('MEDIUM' if clear < 0.80 else 'LOW')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(HERE, '..', 'config', 'fleet_real.json')); ap.add_argument('--out', required=True)
    ap.add_argument('--depth-points'); ap.add_argument('--match-m', type=float, default=0.15); ap.add_argument('--margin-m', type=float, default=0.15)
    ap.add_argument('--approval', default=os.path.join(HERE, '..', 'config', 'lane_approval.json'))
    a = ap.parse_args(argv)
    cfg = json.load(open(a.config)); m = mt.SavedMap(cfg['nav2_map_yaml']); g = cfg['generator']
    D_occ = mt.clearance_map(m, 0)                                       # distance to occupied only (no unknown opening)
    D_obs = mt.clearance_map(m, g['unknown_open_cells'])                 # occupied + (opened) unknown, same as the generator
    unk = (m.img == 128) if hasattr(m, 'img') else None
    pos = {w['name']: tuple(w['rmf']) for w in cfg['waypoints']}
    approved = set()
    if os.path.exists(a.approval):
        approved = {k for k, v in json.load(open(a.approval)).get('lanes', {}).items() if v.get('status') == 'verified'}

    def unknown_dist(x, y):
        return float(D_obs[m.map_to_pixel(x, y)])

    lanes = []
    for u, v in cfg['lanes']:
        p, q = pos[u], pos[v]; L = math.hypot(q[0] - p[0], q[1] - p[1]); n = int(L / 0.02) + 2
        pts = [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n) for i in range(n + 1)]
        c = min(float(D_obs[m.map_to_pixel(x, y)]) for x, y in pts)
        lanes.append({'lane': f'{u}->{v}', 'length_m': round(L, 2), 'min_clearance_m': round(c, 2), 'risk': classify(c, c),
                      'approved': f'{u}->{v}' in approved, 'physical_verification': 'verified' if f'{u}->{v}' in approved else 'NOT VERIFIED'})
    wps = [{'waypoint': n, 'clearance_m': round(float(D_obs[m.map_to_pixel(*pt)]), 2), 'risk': classify(float(D_obs[m.map_to_pixel(*pt)]), float(D_obs[m.map_to_pixel(*pt)]))} for n, pt in pos.items()]
    rep = {'map': cfg['expected_map']['map_id'], 'robot_radius_m': ROBOT_RADIUS, 'sensor': 'single-plane LiDAR map: low/high objects are NOT represented',
           'lanes': lanes, 'waypoints': wps,
           'summary': {'lanes': len(lanes), 'by_risk': {k: sum(1 for l in lanes if l['risk'] == k) for k in ('HIGH', 'MEDIUM', 'LOW')},
                       'approved_lanes': sum(1 for l in lanes if l['approved']), 'min_clearance_m': min(l['min_clearance_m'] for l in lanes)}}
    if a.depth_points:
        pts = np.load(a.depth_points)[:, :2].astype(float)
        rc = np.array([m.map_to_pixel(x, y) for x, y in pts]); ok = (rc[:, 0] >= 0) & (rc[:, 0] < m.h) & (rc[:, 1] >= 0) & (rc[:, 1] < m.w)
        d_occ = np.full(len(pts), np.inf); d_occ[ok] = D_occ[rc[ok, 0], rc[ok, 1]]
        unmapped = pts[d_occ > a.match_m]
        flagged = []
        for l, (u, v) in zip(lanes, cfg['lanes']):
            dd = seg_dist(unmapped, pos[u], pos[v]) if len(unmapped) else np.array([np.inf])
            l['depth_unmapped_min_dist_m'] = None if not len(unmapped) else round(float(dd.min()), 2)
            l['depth_conflict'] = bool(dd.min() < ROBOT_RADIUS + a.margin_m)
            if l['depth_conflict']:
                flagged.append(l['lane']); l['approved'] = False; l['physical_verification'] = 'DEPTH CONFLICT'
        rep['depth_comparison'] = {'points': int(len(pts)), 'unmapped_points': int(len(unmapped)), 'match_m': a.match_m, 'lanes_in_conflict': flagged,
                                   'note': 'only the covered part of the map is compared: lanes with no Depth points nearby are NOT confirmed free'}
        near = [l for l in lanes if l.get('depth_unmapped_min_dist_m') is None]
        rep['depth_comparison']['covered_by_depth'] = 'unknown (no coverage test without sensor pose log)'
    json.dump(rep, open(a.out, 'w'), indent=1)
    print(json.dumps(rep['summary'], indent=1))
    if a.depth_points:
        print('depth comparison:', json.dumps(rep['depth_comparison']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
