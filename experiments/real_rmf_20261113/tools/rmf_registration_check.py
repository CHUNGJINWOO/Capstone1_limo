#!/usr/bin/env python3
"""Run with the isolated Open-RMF env (source ~/rmf_isolated/env.sh) and PYTHONPATH containing the fleet_rmf adapter dir.
Uses the REAL adapter code (limo_rmf_adapter.adapter_node.build_graph, read-only import) and the REAL RMF library
(rmf_adapter.plan.compute_plan_starts) to decide whether a pose would let the robot register. No ROS graph, no robot, no network."""
import datetime, json, math, os, sys
import numpy as np
import rmf_adapter.plan as plan
from limo_rmf_adapter.adapter_node import build_graph
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_tools as mt

cfg = json.load(open(sys.argv[1]))
m = mt.SavedMap(cfg['nav2_map_yaml'])
D = mt.clearance_map(m, cfg['generator']['unknown_open_cells'])
g, idx = build_graph(cfg, None)
print(f'RMF graph built by the adapter code: {g.num_waypoints} waypoints, {g.num_lanes} lanes (bidirectional lanes count twice), map "{cfg["map_name"]}"')
assert g.num_waypoints == len(cfg['waypoints'])
snap, merge = cfg['initial_waypoint_snap_m'], cfg['merge_waypoint_distance_m']
now = datetime.datetime.now()
def starts(x, y, yaw, dist): return plan.compute_plan_starts(g, cfg['map_name'], np.array([x, y, yaw]), now, dist, 1.0, 1e-8)
def desc(st):
    return 'NOT registered (no start found)' if not st else f'registered: start waypoint idx {st[0].waypoint}, lane={getattr(st[0], "lane", None)}'

poses = [('robot start of that session (0,0)', 0.0, 0.0), ('drive (0.12,-0.27)', 0.12, -0.27), ('drive (0.72,-0.79)', 0.72, -0.79),
         ('drive (1.74,-0.55)', 1.74, -0.55), ('drive (2.73,-1.42)', 2.73, -1.42), ('drive (3.55,-0.02)', 3.55, -0.02), ('drive (4.01,0.56)', 4.01, 0.56)]
print('\n-- recorded real poses, adapter initial snap %.1f m (registration) --' % snap)
reg = 0
for name, x, y in poses:
    st = starts(x, y, 0.0, snap); reg += bool(st)
    print(f'  {name:36s} {desc(st)}')
print(f'  -> {reg}/{len(poses)} of the recorded poses would register')

print('\n-- negative controls (must NOT register) --')
neg = [('Gazebo-frame pose (20.0, 10.0)', 20.0, 10.0), ('outside the map (50, 50)', 50.0, 50.0), ('inside the left wall (-2.0, 0.0)', -2.0, 0.0),
       ('in a big unknown region (10.0,-6.0)', 10.0, -6.0)]
ok_neg = True
for name, x, y in neg:
    st = starts(x, y, 0.0, snap); ok_neg &= (not st)
    print(f'  {name:38s} {desc(st)}')
print('  negative controls rejected:', ok_neg)

print('\n-- sweep: random FREE poses with clearance >= 0.25 m (robot footprint) --')
rng = np.random.default_rng(1)
free = np.argwhere(m.free & (D >= 0.25))
sel = free[rng.choice(len(free), size=3000, replace=False)]
n_reg = 0; far_reg = 0; dists = []
pts = {w['name']: w['rmf'] for w in cfg['waypoints']}
for r, c in sel:
    x, y = m.pixel_to_map(r, c)
    st = starts(x, y, 0.0, snap)
    if st:
        n_reg += 1
        dists.append(min(math.hypot(x - px, y - py) for px, py in pts.values()))
print(f'  registered {n_reg}/{len(sel)} ({100 * n_reg / len(sel):.0f}%); of the registering poses the farthest is {max(dists) if dists else float("nan"):.2f} m from a waypoint (lane snap up to 1.0 m)')
sys.exit(0 if ok_neg else 1)
