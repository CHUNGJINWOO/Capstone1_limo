#!/usr/bin/env python3
"""재생 결과 비교(읽기 전용). 사용(ROS setup 셸): compare.py <재생 실행 폴더> <원본 bag.db3> <새 그림.png> <변형…>

지표: ① 로봇 위치에서 잰 map→odom 보정 크기 ② 그 변형의 실시간 궤적으로 모든 스캔 끝점을 찍었을 때 차지하는 5 cm 칸 수
(같은 벽이 겹쳐 찍힐수록 작다. 참값 비교가 아니라 자기 일관성이다) ③ 최종 지도의 점유 칸 수."""
import json, math, sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from drift import *

run, bag, png, variants = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
db = sqlite3.connect('file:%s?mode=ro' % bag, uri=True)
scans = [(sec(m.header), points(m) + [0.103, 0]) for _, m in read(db, '/scan_slam', LaserScan)]
out, tiles = {}, []
for v in variants:
    d = np.load(f'{run}/{v}/result.npz')
    ob, mo = d['ob'], d['mo']
    ob = ob[np.argsort(ob[:, 0])]; oy = np.unwrap(ob[:, 3])
    odom = lambda t: (np.interp(t, ob[:, 0], ob[:, 1]), np.interp(t, ob[:, 0], ob[:, 2]), np.interp(t, ob[:, 0], oy))
    jumps_p, jumps_y = [], []
    for a, b in zip(mo[:-1], mo[1:]):
        x, y, _ = odom(b[0])
        P = [np.array([m[1], m[2]]) + np.array([[math.cos(m[3]), -math.sin(m[3])], [math.sin(m[3]), math.cos(m[3])]]) @ [x, y] for m in (a, b)]
        jumps_p.append(np.linalg.norm(P[1]-P[0])); jumps_y.append(math.degrees(wrap(b[3]-a[3])))
    jp, jy = np.array(jumps_p), np.array(jumps_y)
    # 궤적: 수신 순서의 map→odom 중 stamp 가 스캔 시각 이후 첫 것(보정이 반영된 값)
    cells = set()
    stamps = np.maximum.accumulate(mo[:, 0])
    for t, p in scans:
        if t < ob[0, 0] or t > ob[-1, 0] or t > stamps[-1]: continue
        m = mo[min(np.searchsorted(stamps, t + 0.8), len(mo)-1)]
        x, y, yaw = odom(t)
        c, s = math.cos(yaw), math.sin(yaw); q = p @ np.array([[c, s], [-s, c]]) + [x, y]
        c, s = math.cos(m[3]), math.sin(m[3]); q = q @ np.array([[c, s], [-s, c]]) + m[1:3]
        cells.update(map(tuple, np.floor(q/0.05).astype(int)))
    g = d['grid']
    out[v] = {'map_to_odom_msgs': len(mo), 'corr_yaw_sum_deg': round(float(np.abs(jy).sum()), 1), 'corr_yaw_max_deg': round(float(np.abs(jy).max()), 1),
              'corr_pos_sum_m': round(float(jp.sum()), 2), 'corr_pos_max_m': round(float(jp.max()), 2), 'corr_over_3deg_or_15cm': int(((np.abs(jy) > 3) | (jp > 0.15)).sum()),
              'final_corr_yaw_deg': round(math.degrees(wrap(mo[-1, 3]-mo[0, 3])), 1), 'scan_cells': len(cells),
              'map_size': [int(g.shape[1]), int(g.shape[0])], 'occupied_cells': int((g >= 65).sum()), 'free_cells': int(((g >= 0) & (g < 25)).sum())}
    img = np.where(g < 0, 180, np.where(g >= 65, 0, 255)).astype(np.uint8)
    im = Image.fromarray(np.flipud(img)).convert('RGB'); im = im.resize((im.width*3, im.height*3), Image.NEAREST)
    ImageDraw.Draw(im).rectangle([0, 0, 60, 16], fill=(255, 255, 255)); ImageDraw.Draw(im).text((4, 2), v, fill=(200, 0, 0))
    tiles.append(im)
W = sum(t.width for t in tiles) + 10*(len(tiles)-1); H = max(t.height for t in tiles)
sheet = Image.new('RGB', (W, H), (90, 60, 160)); x = 0
for t in tiles: sheet.paste(t, (x, 0)); x += t.width + 10
sheet.save(png)
print(json.dumps(out, indent=1))
