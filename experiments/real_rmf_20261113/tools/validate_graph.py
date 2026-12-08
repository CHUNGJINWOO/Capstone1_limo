#!/usr/bin/env python3
"""Independent check of config/fleet_real.json against the SAVED map (separate code path from build_graph.py).
Exit code 1 if any hard check fails. No ROS needed.

Hard checks: identity transform; map file hash and geometry equal the config's `expected_map`; every waypoint on a free cell with
clearance >= wp_clear; every lane sample (1 cm) on free cells with clearance >= lane_clear; no duplicate/too-close waypoints;
graph is one connected component; pixel<->map round trip; the recorded real drive poses lie on free cells (plausibility).
"""
import hashlib
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_tools as mt
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from limo_rmf_real import map_identity as mi

# Live SLAM poses printed from monitor.jsonl of the real drive run_010 (13:14-13:16), map frame of map_002.
# Plausibility only: live poses can differ from the final map by loop-closure corrections.
DRIVE_POSES = [(0.0, 0.0), (0.12, -0.27), (0.26, -0.39), (0.72, -0.79), (1.74, -0.55), (2.45, -0.81), (2.73, -1.42),
               (3.51, -1.16), (3.55, -0.02), (3.71, 0.60), (3.76, 0.42), (4.01, 0.56)]


def main(cfg_path):
    cfg = json.load(open(cfg_path))
    g = cfg['generator']
    m = mt.SavedMap(cfg['nav2_map_yaml'])
    D = mt.clearance_map(m, g['unknown_open_cells'])
    res = []

    def check(name, ok, detail=''):
        res.append((name, bool(ok), detail))
        print(('PASS ' if ok else 'FAIL ') + name + (f'  {detail}' if detail else ''))

    tf = cfg['transform_rmf_from_nav2']
    check('RMF == map frame (identity transform)', tf['rotation_rad'] == 0.0 and tf['translation'] == [0.0, 0.0], str(tf))
    em = cfg['expected_map']
    pgm = os.path.join(os.path.dirname(m.yaml_path), 'map_002.pgm')
    check('map PGM sha256 equals expected_map', hashlib.sha256(open(pgm, 'rb').read()).hexdigest() == em['pgm_sha256'])
    sig, _ = mi.signature_from_pgm(pgm, 'map_002@run_010')
    check('map CONTENT identity (canonical cells sha256 + map_id) equals expected_map', sig['content_sha256'] == em.get('content_sha256') and sig['map_id'] == em.get('map_id') and sig['shape'] == em.get('shape'), em.get('map_id', 'MISSING'))
    check('map geometry equals expected_map', (m.res, m.ox, m.oy, m.w, m.h) == (em['resolution'], em['origin'][0], em['origin'][1], em['width'], em['height']),
          f'{m.w}x{m.h} res {m.res} origin ({m.ox},{m.oy})')
    rt = mt.roundtrip_errors(m)
    check('pixel<->map round trip', rt['pixel_roundtrip_mismatches'] == 0 and rt['max_map_to_pixel_to_map_error_m'] <= rt['bound_m'] + 1e-9,
          f"mismatches {rt['pixel_roundtrip_mismatches']}/{rt['samples']}, max err {rt['max_map_to_pixel_to_map_error_m']:.4f} m <= {rt['bound_m']:.4f} m")

    wps = {w['name']: w['rmf'] for w in cfg['waypoints']}
    check('waypoint names unique', len(wps) == len(cfg['waypoints']))
    bad = [n for n, (x, y) in wps.items() if not (m.is_free_at(x, y) and D[m.map_to_pixel(x, y)] >= g['wp_clear'] - 1e-9)]
    wc = [D[m.map_to_pixel(x, y)] for x, y in wps.values()]
    check(f"all waypoints free with clearance >= {g['wp_clear']} m", not bad, f'{len(wps)} waypoints, min clearance {min(wc):.2f} m, bad {bad[:3]}')
    names = list(wps)
    close = [(a, b) for i, a in enumerate(names) for b in names[i + 1:] if math.hypot(wps[a][0] - wps[b][0], wps[a][1] - wps[b][1]) < cfg['merge_waypoint_distance_m']]
    check('no waypoint pair closer than merge_waypoint_distance_m', not close, str(close[:2]))

    lane_bad = []
    lane_min = float('inf')
    longest = 0.0
    for a, b in cfg['lanes']:
        p, q = wps[a], wps[b]
        L = math.hypot(q[0] - p[0], q[1] - p[1])
        longest = max(longest, L)
        n = int(L / 0.01) + 2
        for i in range(n + 1):
            t = i / n
            x, y = p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t
            r, c = m.map_to_pixel(x, y)
            if not (m.in_bounds(r, c) and m.free[r, c]) or D[r, c] < g['lane_clear'] - 1e-9:
                lane_bad.append((a, b)); break
            lane_min = min(lane_min, D[r, c])
    check(f"all lanes on free cells with clearance >= {g['lane_clear']} m", not lane_bad,
          f'{len(cfg["lanes"])} lanes, min clearance along lanes {lane_min:.2f} m, longest {longest:.2f} m, bad {lane_bad[:3]}')

    ch = [w['name'] for w in cfg['waypoints'] if w.get('charger')]
    ph = cfg.get('charger_placeholder') or {}
    check('exactly one charging waypoint, declared as an UNVERIFIED placeholder', len(ch) == 1 and ph.get('waypoint') == ch[0] and ph.get('unverified') is True, str(ch))
    parent = {n: n for n in names}

    def find(u):
        while parent[u] != u:
            parent[u] = parent[parent[u]]; u = parent[u]
        return u
    for a, b in cfg['lanes']:
        parent[find(a)] = find(b)
    check('graph is one connected component', len({find(n) for n in names}) == 1)

    on_free = [(x, y) for x, y in DRIVE_POSES if m.is_free_at(x, y)]
    check('recorded real drive poses lie on free map cells', len(on_free) == len(DRIVE_POSES), f'{len(on_free)}/{len(DRIVE_POSES)}; clearance at them (m): ' +
          ' '.join(f'{D[m.map_to_pixel(x, y)]:.2f}' for x, y in DRIVE_POSES))

    near = []
    for x, y in DRIVE_POSES:
        dw = min(math.hypot(x - wx, y - wy) for wx, wy in wps.values())
        near.append(dw)
    print('INFO distance of each recorded pose to the nearest waypoint (m):', ' '.join(f'{d:.2f}' for d in near))
    failed = [n for n, ok, _ in res if not ok]
    print('\nRESULT:', 'ALL PASS' if not failed else f'FAILED {failed}')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'fleet_real.json'))
