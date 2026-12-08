#!/usr/bin/env python3
"""[노트북, 읽기 전용] Cartographer 재생 결과와 SLAM Toolbox 재생 결과(d36 result.npz)를 같은 방법으로 비교한다.
사용(ROS setup 셸): metrics.py <원본 bag.db3> <새 결과.json> <새 그림.png(비공개 경로)> <이름=npz=발행 stamp 앞당김 초>…

학습 메모
  * 정의는 d36 mapdrift/compare.py 와 같다: map->odom 이 바뀔 때 로봇 위치에서 잰 보정량, 실시간 궤적으로 같은 /scan_slam 끝점을 찍은 5 cm 칸 수.
  * SLAM Toolbox 는 map->odom stamp 를 transform_timeout(0.8 s)만큼 앞당겨 찍는다 → 0.8. Cartographer 는 현재 시각 → 0.0.
  * Cartographer 의 map 좌표는 odom 과 회전이 다르다(시작 자세 기준). 비스듬한 벽은 칸을 더 많이 차지하므로, 칸 수와 그림은
    첫 map->odom 을 없애 '시작 시 odom 방향'으로 맞춘 좌표에서 센다. 점유 칸 수(최종 지도)는 방향 보정 전 격자의 값이다.
  * map->odom 을 계속 내는 방식(Cartographer 50 Hz)과 스캔마다 뛰는 방식을 비교하려고 1 s 간격 표본 보정도 함께 낸다.
  * 어느 것도 참값 비교가 아니다.
"""
import json
import math
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'experiments/d36_aruco_localize_20261204_A7k2/mapdrift'))
from drift import points, read, sec, wrap, sqlite3, LaserScan       # noqa: E402  (d36 도구 재사용, 읽기만)


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def main():
    bag, out_json, out_png, specs = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
    db = sqlite3.connect('file:%s?mode=ro' % bag, uri=True)
    scans = [(sec(m.header), points(m) + [0.103, 0]) for _, m in read(db, '/scan_slam', LaserScan)]
    result, tiles = {}, []
    for spec in specs:
        name, path, lead = spec.split('=')
        lead = float(lead)
        d = np.load(path)
        ob, mo, g = d['ob'], d['mo'], d['grid']
        ob = ob[np.argsort(ob[:, 0])]
        oy = np.unwrap(ob[:, 3])

        def odom(t):
            return np.array([np.interp(t, ob[:, 0], ob[:, 1]), np.interp(t, ob[:, 0], ob[:, 2])]), np.interp(t, ob[:, 0], oy)
        mo_t = mo[:, 0] - lead                                   # 실제 보정 시각
        order = np.maximum.accumulate(mo_t)

        def corrections(rows, times):
            jp, jy = [], []
            for a, b, t in zip(rows[:-1], rows[1:], times[1:]):
                x, _ = odom(t)
                pa, pb = a[1:3] + rot(a[3]) @ x, b[1:3] + rot(b[3]) @ x
                jp.append(np.linalg.norm(pb - pa))
                jy.append(math.degrees(wrap(b[3] - a[3])))
            jp, jy = np.array(jp), np.array(jy)
            return {'yaw_sum_deg': round(float(np.abs(jy).sum()), 1), 'yaw_max_deg': round(float(np.abs(jy).max()), 1),
                    'pos_sum_m': round(float(jp.sum()), 2), 'pos_max_m': round(float(jp.max()), 2),
                    'over_3deg_or_15cm': int(((np.abs(jy) > 3) | (jp > 0.15)).sum())}
        per_msg = corrections(mo, mo_t)
        grid_t = np.arange(order[0], order[-1], 1.0)
        idx = np.clip(np.searchsorted(order, grid_t, side='right') - 1, 0, len(mo) - 1)
        per_s = corrections(mo[idx], grid_t)
        back = rot(-mo[0, 3])
        cells, used = set(), 0
        for t, p in scans:
            if t < ob[0, 0] or t > ob[-1, 0] or t > order[-1] or t < order[0]:
                continue
            m = mo[min(np.searchsorted(order, t), len(mo) - 1)]
            x, yaw = odom(t)
            q = (p @ rot(yaw).T + x) @ rot(m[3]).T + m[1:3]
            q = (q - mo[0, 1:3]) @ back.T
            cells.update(map(tuple, np.floor(q / 0.05).astype(int)))
            used += 1
        known = np.argwhere(g >= 0)
        occ = np.argwhere(g >= 65)
        ang = mo[0, 3]
        pts = occ[:, ::-1] * 0.05 @ rot(-ang).T if len(occ) else np.zeros((1, 2))
        ext = np.percentile(pts, 99.5, axis=0) - np.percentile(pts, 0.5, axis=0)
        result[name] = {'map_to_odom_msgs': len(mo), 'duration_s': round(float(order[-1] - order[0]), 1), 'per_message': per_msg, 'per_1s': per_s,
                        'final_corr_yaw_deg': round(math.degrees(wrap(mo[-1, 3] - mo[0, 3])), 1), 'scan_cells': len(cells), 'scans_used': used,
                        'map_size': [int(g.shape[1]), int(g.shape[0])], 'occupied_cells': int(len(occ)),
                        'free_cells': int(((g >= 0) & (g < 25)).sum()), 'known_cells': int(len(known)),
                        'occupied_extent_m_start_aligned': [round(float(ext[0]), 1), round(float(ext[1]), 1)]}
        if 'raw' in d.files:                                      # Cartographer 확률 지도: 문턱을 바꾸면 점유 칸이 얼마나 달라지는지
            result[name]['occupied_cells_if_prob_ge65'] = int((d['raw'] >= 65).sum())
        img = np.where(g < 0, 180, np.where(g >= 65, 0, 255)).astype(np.uint8)
        im = Image.fromarray(np.flipud(img)).rotate(-math.degrees(ang), expand=True, fillcolor=180)
        box = Image.fromarray((np.array(im) != 180).astype(np.uint8) * 255).getbbox()
        im = im.crop(box).convert('RGB')
        im = im.resize((im.width * 2, im.height * 2), Image.NEAREST)
        canvas = Image.new('RGB', (max(im.width, 170), im.height + 18), (255, 255, 255))
        canvas.paste(im, (0, 18))
        ImageDraw.Draw(canvas).text((4, 4), name, fill=(200, 0, 0))
        tiles.append(canvas)
    sheet = Image.new('RGB', (sum(t.width for t in tiles) + 10 * (len(tiles) - 1), max(t.height for t in tiles)), (90, 60, 160))
    x = 0
    for t in tiles:
        sheet.paste(t, (x, 0))
        x += t.width + 10
    assert not Path(out_png).exists()
    sheet.save(out_png)
    with open(out_json, 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    print(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
