#!/usr/bin/env python3
"""GT-free geometry diagnostics of a saved ROS occupancy map (PGM+YAML). Read-only on inputs.

usage: map_geometry.py MAP.yaml [--json OUT.json] [--png OUT.png]
Metrics (none of them is an absolute accuracy: there is no ground truth in this repository for these maps):
  * dominant wall direction (mod 90 deg) and concentration R4 of edge directions (1 = all walls parallel/perpendicular to one grid)
  * per-block dominant direction spread (std over a 4x4 grid of blocks): a pure global rotation gives 0, bending / accumulated drift raises it
  * mean wall band thickness in cells (2*area/perimeter of occupied cells): duplicated / doubled walls and smeared walls raise it
A uniform rotation of the whole map relative to the map axes is NOT an error by itself (the map frame is the robot's initial pose);
only the block spread, the concentration and the thickness say something about the map's internal consistency.
"""
import argparse, json, math, os, sys, warnings
warnings.filterwarnings('ignore')
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi


def load(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta['image'])))
    occ_t, free_t = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.25))
    p = (255 - img) / 255.0 if not meta.get('negate', 0) else img / 255.0
    occ = p > occ_t
    free = p < free_t
    return meta, img, occ, free


def edge_dirs(occ, sigma=1.0):
    f = ndi.gaussian_filter(occ.astype(float), sigma)
    gy, gx = np.gradient(f)
    mag = np.hypot(gx, gy)
    wall_dir = (np.degrees(np.arctan2(gy, gx)) + 90.0) % 180.0     # direction along the wall, image coordinates
    return wall_dir, mag


def r4(theta_deg, w):
    z = np.sum(w * np.exp(1j * np.radians(theta_deg) * 4.0))
    s = np.sum(w)
    if s <= 0:
        return None, 0.0
    ang = (math.degrees(np.angle(z)) / 4.0) % 90.0
    return ang, float(abs(z) / s)


def analyze(yaml_path):
    meta, img, occ, free = load(yaml_path)
    h, w = occ.shape
    th, mag = edge_dirs(occ)
    sel = mag > 0.15
    dom, conc = r4(th[sel], mag[sel])
    blocks = []
    for by in range(4):
        for bx in range(4):
            sl = (slice(by * h // 4, (by + 1) * h // 4), slice(bx * w // 4, (bx + 1) * w // 4))
            m = sel[sl]
            if m.sum() < 80:
                continue
            a, c = r4(th[sl][m], mag[sl][m])
            blocks.append((a, c, int(m.sum())))
    if blocks:
        zs = np.array([np.exp(1j * math.radians(a) * 4.0) * n for a, c, n in blocks])
        mean = np.angle(zs.sum())
        dev = [((math.degrees(math.atan2(math.sin(math.radians(a) * 4 - mean), math.cos(math.radians(a) * 4 - mean)))) / 4.0) for a, c, n in blocks]
        spread = float(np.sqrt(np.average(np.square(dev), weights=[n for _, _, n in blocks])))
    else:
        spread = None
    er = ndi.binary_erosion(occ)
    perim = int((occ & ~er).sum())
    area = int(occ.sum())
    thick = 2.0 * area / perim if perim else None
    res = float(meta['resolution'])
    return {
        'yaml': yaml_path, 'shape_hw': [h, w], 'resolution_m': res, 'origin': meta['origin'][:3],
        'occupied_cells': area, 'free_cells': int(free.sum()), 'unknown_cells': int(h * w - area - free.sum()),
        'dominant_wall_dir_mod90_deg_image_frame': None if dom is None else round(dom, 2),
        'edge_direction_concentration_R4': round(conc, 3),
        'block_direction_spread_deg': None if spread is None else round(spread, 2),
        'blocks_used': len(blocks), 'block_dirs_deg': [round(a, 1) for a, c, n in blocks],
        'mean_wall_thickness_cells': None if thick is None else round(thick, 2),
        'mean_wall_thickness_m': None if thick is None else round(thick * res, 3),
    }


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('yaml'); ap.add_argument('--json'); ap.add_argument('--png')
    a = ap.parse_args()
    r = analyze(a.yaml)
    print(json.dumps(r, indent=1))
    if a.json:
        json.dump(r, open(a.json, 'w'), indent=1)
    if a.png:
        meta, img, occ, free = load(a.yaml)
        rgb = np.stack([img] * 3, -1).astype(np.uint8)
        Image.fromarray(rgb).resize((img.shape[1] * 3, img.shape[0] * 3), Image.NEAREST).save(a.png)


if __name__ == '__main__':
    main()
