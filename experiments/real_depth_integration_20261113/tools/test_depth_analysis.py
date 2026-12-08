"""Offline checks for depth_analysis.py with synthetic data (no ROS, no robot). Run: python3 -I tools/test_depth_analysis.py"""
import math
import sys
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
import depth_analysis as da

rng = np.random.default_rng(1)
fails = []


def check(name, cond, detail=''):
    print(('PASS ' if cond else 'FAIL ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


# flat floor, correct extrinsics
xs, ys = rng.uniform(0.4, 1.6, 4000), rng.uniform(-0.3, 0.3, 4000)
floor = np.c_[xs, ys, rng.normal(0, 0.004, 4000)]
f = da.fit_floor_plane(floor)
check('floor fit: correct extrinsic gives ~0', f and abs(f['c']) < 0.01 and abs(f['pitch_deg']) < 0.5, str(f and {k: round(v, 3) for k, v in f.items() if k != 'n'}))

# camera pitched 3 degrees too low -> floor tilts by +3 deg in body frame
tilt = floor.copy(); tilt[:, 2] += np.tan(math.radians(3.0)) * tilt[:, 0]
f2 = da.fit_floor_plane(tilt)
check('floor fit: 3 deg pitch error is measured', f2 and abs(f2['pitch_deg'] - 3.0) < 0.5, str(f2 and round(f2['pitch_deg'], 2)))
check('floor fit: z_at_1m shows ~5 cm error', f2 and abs(f2['z_at_1m'] - 0.0524) < 0.01, str(f2 and round(f2['z_at_1m'], 3)))

# height offset: camera 0.10 m too high in the TF -> floor appears 0.10 m below... (z=-0.10)
low = floor.copy(); low[:, 2] -= 0.10
f3 = da.fit_floor_plane(low)
check('floor fit: -0.10 m height error measured', f3 and abs(f3['c'] + 0.10) < 0.01, str(f3 and round(f3['c'], 3)))

# too few points
check('floor fit: refuses with few points', da.fit_floor_plane(floor[:10]) is None)

# clusters: a chair leg (thin, tall), a caster bar (long, low), a floor patch, a table underside
leg = np.c_[rng.normal(1.0, 0.01, 40), rng.normal(0.1, 0.01, 40), rng.uniform(0.03, 0.30, 40)]
bar = np.c_[rng.uniform(1.5, 1.8, 60), rng.normal(-0.3, 0.01, 60), rng.uniform(0.04, 0.12, 60)]
patch = np.c_[rng.uniform(0.6, 0.9, 80), rng.uniform(-0.2, 0.0, 80), rng.uniform(0.026, 0.05, 80)]
under = np.c_[rng.uniform(2.0, 2.3, 60), rng.normal(0.3, 0.05, 60), rng.uniform(0.22, 0.34, 60)]
cl = da.cluster_grid(np.vstack([leg, bar, patch, under]))
labels = {da.classify(c) for c in cl}
check('clusters: four separate objects found', len(cl) == 4, f'n={len(cl)}')
check('classify: leg/low_bar/floor_suspect/overhang all present', labels >= {'leg_like', 'low_bar_like', 'floor_suspect', 'overhang_like'}, str(sorted(labels)))

# histogram and forward sector
h = da.histogram(np.vstack([leg, bar]))
check('histogram: counts add up', sum(h['range'].values()) == 100 and sum(h['height'].values()) <= 100, str(h['range']))
check('forward_sector_min finds the leg', abs(da.forward_sector_min(leg, 0.25) - leg[:, 0].min()) < 1e-9)
check('forward_sector_min None when blocked sideways', da.forward_sector_min(bar, 0.1) is None)

# costmap geometry: one lethal cell 1.0 m ahead of a robot at (2,3) facing +y (yaw 90 deg)
w = h_ = 100
grid = np.zeros((h_, w), dtype=np.int8)
origin_x, origin_y, res = 0.0, 0.0, 0.05
cell_x, cell_y = int((2.0 - origin_x) / res), int((4.0 - origin_y) / res)
grid[cell_y, cell_x] = 100
d = da.costmap_forward_min(grid.ravel(), w, h_, res, origin_x, origin_y, 2.0, 3.0, math.pi / 2)
check('costmap_forward_min: 1.0 m ahead after rotation', d is not None and abs(d - 1.0) < 0.06, str(d))
d2 = da.costmap_forward_min(grid.ravel(), w, h_, res, origin_x, origin_y, 2.0, 3.0, -math.pi / 2)
check('costmap_forward_min: nothing behind', d2 is None)

print('\nRESULT:', 'ALL PASS' if not fails else f'FAILED {fails}')
sys.exit(1 if fails else 0)
