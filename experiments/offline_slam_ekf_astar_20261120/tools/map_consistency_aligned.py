#!/usr/bin/env python3
"""Pose-correction-tolerant map consistency (GT-free). For each (strided) scan, start from the run's online pose, search +-WIN m / +-ANG deg for the pose
that best puts the scan endpoints on the run's FINAL occupied cells, and score that best alignment. This removes the bias of scoring online poses against a map
that loop closure shifted afterwards. High score = the map really contains walls where this scan sees them (little smear/doubling); the size of the needed
correction says how far the online trajectory is from the final map. Self-consistency only: favours maps made from the same scans, so compare runs made from the same input.
usage: map_consistency_aligned.py RUN_DIR SCANS.npz [--json OUT] [--stride 6] [--win 1.0] [--ang 6]"""
import argparse, csv, json, os, warnings
warnings.filterwarnings('ignore')
import numpy as np, yaml
from PIL import Image
from scipy import ndimage as ndi

ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('scans'); ap.add_argument('--json'); ap.add_argument('--stride', type=int, default=6)
ap.add_argument('--win', type=float, default=1.0); ap.add_argument('--ang', type=float, default=6.0)
a = ap.parse_args()
meta = yaml.safe_load(open(os.path.join(a.run, 'map.yaml')))
img = np.array(Image.open(os.path.join(a.run, meta['image'])))
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = img.shape
occ = (255 - img) / 255.0 > meta['occupied_thresh']
dist = ndi.distance_transform_edt(~occ) * res
rows = {'map_odom': [], 'odom_base': []}
for r in csv.DictReader(open(os.path.join(a.run, 'tf.csv'))):
    if r['kind'] in rows:
        rows[r['kind']].append((float(r['t']), float(r['x']), float(r['y']), 2 * np.arctan2(float(r['qz']), float(r['qw']))))
mo, ob = np.array(rows['map_odom']), np.array(rows['odom_base'])
S = np.load(a.scans)
t, rng = S['t'], S['ranges']; lx, ly, lth = S['laser_xyth']
ang = S['angle_min'] + np.arange(rng.shape[1]) * S['angle_inc']
SIG = 0.05


def score(wx, wy):                     # wx, wy: (C, N) -> mean gaussian proximity, (C,)
    cx = np.clip(((wx - ox) / res).astype(int), 0, W - 1); cy = np.clip(H - 1 - ((wy - oy) / res).astype(int), 0, H - 1)
    d = dist[cy, cx]
    inside = (wx > ox) & (wx < ox + W * res) & (wy > oy) & (wy < oy + H * res)
    return (np.exp(-d * d / (2 * SIG * SIG)) * inside).mean(1), (d <= res * 1.01).mean(1)


def poses(c0, ds, das):
    gx, gy, gth = c0
    X, Y, T = np.meshgrid(ds, ds, das, indexing='ij')
    return gx + X.ravel(), gy + Y.ravel(), gth + T.ravel()


best_s, best_c, shift, rot, online_s = [], [], [], [], []
for i in range(0, len(t), a.stride):
    j = np.searchsorted(ob[:, 0], t[i]) - 1; k = np.searchsorted(mo[:, 0], t[i]) - 1
    if j < 0 or k < 0 or j >= len(ob) - 1 or k >= len(mo) - 1:
        continue
    bx, by, bth = ob[j, 1:4]; mx, my, mth = mo[k, 1:4]
    g = (mx + np.cos(mth) * bx - np.sin(mth) * by, my + np.sin(mth) * bx + np.cos(mth) * by, mth + bth)
    ok = np.isfinite(rng[i]) & (rng[i] > S['rmin']) & (rng[i] < min(S['rmax'], 9.0))
    if ok.sum() < 40:
        continue
    px = lx + rng[i][ok] * np.cos(ang[ok] + lth); py = ly + rng[i][ok] * np.sin(ang[ok] + lth)

    def run(c0, ds, das):
        gx, gy, gth = poses(c0, ds, das)
        wx = gx[:, None] + np.cos(gth)[:, None] * px[None] - np.sin(gth)[:, None] * py[None]
        wy = gy[:, None] + np.sin(gth)[:, None] * px[None] + np.cos(gth)[:, None] * py[None]
        s, c = score(wx, wy); m = int(np.argmax(s)); return (gx[m], gy[m], gth[m]), s[m], c[m]
    s0, _ = score((g[0] + np.cos(g[2]) * px - np.sin(g[2]) * py)[None], (g[1] + np.sin(g[2]) * px + np.cos(g[2]) * py)[None])
    p1, _, _ = run(g, np.arange(-a.win, a.win + 1e-9, 0.1), np.radians(np.arange(-a.ang, a.ang + 1e-9, 2.0)))
    p2, s2, c2 = run(p1, np.arange(-0.1, 0.1001, 0.02), np.radians(np.arange(-2.0, 2.001, 0.5)))
    online_s.append(float(s0[0])); best_s.append(float(s2)); best_c.append(float(c2))
    shift.append(float(np.hypot(p2[0] - g[0], p2[1] - g[1]))); rot.append(float(abs(np.degrees(np.arctan2(np.sin(p2[2] - g[2]), np.cos(p2[2] - g[2]))))))
out = {'run': a.run, 'scans_scored': len(best_s), 'search_window_m': a.win, 'search_angle_deg': a.ang,
       'aligned_score_mean': round(float(np.mean(best_s)), 4), 'aligned_within_1cell_mean': round(float(np.mean(best_c)), 4),
       'online_score_mean': round(float(np.mean(online_s)), 4),
       'needed_shift_median_m': round(float(np.median(shift)), 3), 'needed_shift_p90_m': round(float(np.percentile(shift, 90)), 3),
       'needed_rot_median_deg': round(float(np.median(rot)), 2), 'needed_rot_p90_deg': round(float(np.percentile(rot, 90)), 2),
       'frac_scans_hitting_window_edge': round(float(np.mean(np.array(shift) > a.win * 0.95)), 3)}
print(json.dumps(out))
if a.json:
    json.dump(out, open(a.json, 'w'), indent=1)
