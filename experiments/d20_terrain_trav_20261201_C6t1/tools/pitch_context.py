#!/usr/bin/env python3
"""기록별 깊이 장면 확인과 근거리 열 방향 바닥 맞춤. 사용(ROS source 뒤): python3 -s -B tools/pitch_context.py <run_id>"""
import json, math, sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(0, str(ROOT / 'tools'))
import calibrate as C, calibrate_bag as CB          # noqa: E402
from run_real_bags import BAGS                      # noqa: E402
out = ROOT / 'runs' / sys.argv[1]; out.mkdir(exist_ok=False)
res, tiles = {}, []
for name, bag in BAGS.items():
    depths, info, tf, _, _ = CB.read_bag(bag, 20)
    st = np.stack([np.frombuffer(bytes(i.data), np.uint16).reshape(i.height, i.width) * 1e-3 for i in depths])
    st = np.where(st > 0, st, np.nan)
    with np.errstate(all='ignore'):
        med = np.nanmedian(st, 0)
    k = info.k
    h, w = med.shape
    v, u = np.mgrid[0:h:2, 0:w:2]; z = med[::2, ::2]
    ok = np.isfinite(z) & (z > 0.25) & (z < 1.8) & (v > h // 2)
    z, u, v = z[ok], u[ok], v[ok]
    pts = np.stack(((u - k[2]) / k[0] * z, (v - k[5]) / k[4] * z, z), 1)
    strips = {}
    for lo, hi in ((0.30, 0.45), (0.30, 0.55), (0.35, 0.80)):
        s = (pts[:, 2] >= lo) & (pts[:, 2] < hi)
        if s.sum() > 800:
            fit = C.ransac_plane(pts[s], C.CalParams(), np.random.default_rng(0))
            if fit:
                pitch, roll = C.angles_from_normal(fit[0])
                strips['%.2f-%.2f' % (lo, hi)] = {'n': int(s.sum()), 'inlier': round(float(fit[2].mean()), 3), 'optical_pitch_deg': round(math.degrees(pitch), 2), 'h_m': round(fit[1], 4)}
    res[name] = {'stamp': depths[0].header.stamp.sec, 'frame': depths[0].header.frame_id, 'near_fits': strips}
    img = np.where(np.isfinite(med), np.clip(255 - (med - 0.25) / 2.0 * 220, 20, 255), 0).astype(np.uint8)
    t = Image.fromarray(img).convert('RGB'); ImageDraw.Draw(t).text((6, 6), name, fill=(255, 60, 60)); tiles.append(t)
sheet = Image.new('RGB', (1290, 810), (80, 0, 80))
for i, t in enumerate(tiles):
    sheet.paste(t, ((i % 2) * 650, (i // 2) * 410))
sheet.save(out / 'depth_sheet.png')
(out / 'results.json').write_text(json.dumps(res, indent=1))
print(json.dumps(res, indent=1))
