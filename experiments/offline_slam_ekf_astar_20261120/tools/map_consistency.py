#!/usr/bin/env python3
"""GT-free consistency of a SLAM run: how well do the run's own scans (placed with the run's online map->odom * odom->base_footprint) land on the run's
FINAL occupied cells. Smeared / doubled walls and rotated sections lower the score. It is NOT an absolute accuracy and it favours maps built from the same
scans (self-consistency), so it is only meaningful for comparing runs made from the same input.
usage: map_consistency.py RUN_DIR SCANS.npz [--json OUT]    (RUN_DIR has map.yaml, map.pgm, tf.csv)"""
import argparse, csv, json, os, warnings
warnings.filterwarnings('ignore')
import numpy as np, yaml
from PIL import Image
from scipy import ndimage as ndi

ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('scans'); ap.add_argument('--json'); ap.add_argument('--stride', type=int, default=3)
a = ap.parse_args()
meta = yaml.safe_load(open(os.path.join(a.run, 'map.yaml')))
img = np.array(Image.open(os.path.join(a.run, meta['image'])))
res = meta['resolution']; ox, oy = meta['origin'][:2]
occ = (255 - img) / 255.0 > meta['occupied_thresh']
dist = ndi.distance_transform_edt(~occ) * res                   # metres to nearest occupied cell
rows = {'map_odom': [], 'odom_base': []}
for r in csv.DictReader(open(os.path.join(a.run, 'tf.csv'))):
    if r['kind'] in rows:
        qz, qw = float(r['qz']), float(r['qw'])
        rows[r['kind']].append((float(r['t']), float(r['x']), float(r['y']), 2 * np.arctan2(qz, qw)))
mo, ob = np.array(rows['map_odom']), np.array(rows['odom_base'])
S = np.load(a.scans)
t, rng = S['t'], S['ranges']; lx, ly, lth = S['laser_xyth']
ang = S['angle_min'] + np.arange(rng.shape[1]) * S['angle_inc']
d_all, n_scans = [], 0
for i in range(0, len(t), a.stride):
    if t[i] < max(mo[0, 0], ob[0, 0]):
        continue
    j = np.searchsorted(ob[:, 0], t[i]) - 1; k = np.searchsorted(mo[:, 0], t[i]) - 1
    if j < 0 or k < 0 or j >= len(ob) - 1 or k >= len(mo) - 1:
        continue
    bx, by, bth = ob[j, 1:4]
    mx, my, mth = mo[k, 1:4]
    gx, gy, gth = mx + np.cos(mth) * bx - np.sin(mth) * by, my + np.sin(mth) * bx + np.cos(mth) * by, mth + bth
    ok = np.isfinite(rng[i]) & (rng[i] > S['rmin']) & (rng[i] < min(S['rmax'], 9.0))
    px = lx + rng[i][ok] * np.cos(ang[ok] + lth); py = ly + rng[i][ok] * np.sin(ang[ok] + lth)
    wx = gx + np.cos(gth) * px - np.sin(gth) * py; wy = gy + np.sin(gth) * px + np.cos(gth) * py
    cx = ((wx - ox) / res).astype(int); cy = img.shape[0] - 1 - ((wy - oy) / res).astype(int)
    m = (cx >= 0) & (cx < img.shape[1]) & (cy >= 0) & (cy < img.shape[0])
    d_all.append(dist[cy[m], cx[m]]); n_scans += 1
d = np.concatenate(d_all)
out = {'run': a.run, 'scans_scored': n_scans, 'endpoints': int(len(d)),
       'frac_within_1_cell': round(float((d <= res * 1.01).mean()), 4), 'frac_within_2_cells': round(float((d <= res * 2.01).mean()), 4),
       'frac_within_4_cells': round(float((d <= res * 4.01).mean()), 4), 'median_dist_m': round(float(np.median(d)), 4), 'p90_dist_m': round(float(np.percentile(d, 90)), 4)}
print(json.dumps(out))
if a.json:
    json.dump(out, open(a.json, 'w'), indent=1)
