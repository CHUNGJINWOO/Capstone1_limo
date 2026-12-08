#!/usr/bin/env python3
"""Deterministic start/goal cases on a saved map (GT-free). usage: make_cases.py MAP.yaml OUT.json [--n 80] [--seed 7]
Random pairs inside the largest free region whose clearance >= 0.30 m (so a path should exist), 2-10 m apart, plus special cases: goal in an occupied cell,
goal in the inflation band, goal in unknown space, goal outside the map, and 'blocked': a pair whose straight path is then blocked by a synthetic box (see planner_bench)."""
import argparse, json, os, random, warnings
warnings.filterwarnings('ignore')
import numpy as np, yaml
from PIL import Image
from scipy import ndimage as ndi

ap = argparse.ArgumentParser(); ap.add_argument('yaml'); ap.add_argument('out'); ap.add_argument('--n', type=int, default=80); ap.add_argument('--seed', type=int, default=7)
a = ap.parse_args()
m = yaml.safe_load(open(a.yaml)); img = np.array(Image.open(os.path.join(os.path.dirname(a.yaml), m['image'])))
res = m['resolution']; ox, oy = m['origin'][:2]; H, W = img.shape
p = (255 - img) / 255.0
occ, free = p > m['occupied_thresh'], p < m['free_thresh']
dist = ndi.distance_transform_edt(~occ) * res
good = free & (dist >= 0.30)
lab, n = ndi.label(good); big = np.argmax(np.bincount(lab.ravel())[1:]) + 1; region = lab == big
ys, xs = np.nonzero(region)
w = lambda cx, cy: (ox + (cx + 0.5) * res, oy + (H - 1 - cy + 0.5) * res)
rnd = random.Random(a.seed); cases = []
while len(cases) < a.n:
    i, j = rnd.randrange(len(xs)), rnd.randrange(len(xs)); d = np.hypot(xs[i] - xs[j], ys[i] - ys[j]) * res
    if 2.0 <= d <= 10.0:
        cases.append({'id': f'rand{len(cases):02d}', 'kind': 'random', 'start': w(xs[i], ys[i]), 'goal': w(xs[j], ys[j]), 'euclid_m': round(float(d), 2)})
s = cases[0]['start']
def special(kind, mask, note):
    yy, xx = np.nonzero(mask)
    if len(xx):
        k = rnd.randrange(len(xx)); cases.append({'id': kind, 'kind': kind, 'start': s, 'goal': w(xx[k], yy[k]), 'note': note})
special('goal_in_occupied', occ & ndi.binary_erosion(occ), 'goal cell is a wall')
special('goal_in_inflation', (dist > 0.05) & (dist < 0.15) & free, 'goal inside the inscribed radius (robot_radius 0.18)')
special('goal_in_unknown', (~occ & ~free) & (dist > 0.6), 'goal in unknown space (allow_unknown decides)')
cases.append({'id': 'goal_outside_map', 'kind': 'goal_outside_map', 'start': s, 'goal': (ox - 3.0, oy - 3.0), 'note': 'outside the map'})
json.dump({'map': a.yaml, 'seed': a.seed, 'cases': cases}, open(a.out, 'w'), indent=1)
print(len(cases), 'cases; free region cells', int(region.sum()))
