#!/usr/bin/env python3
"""[Claude-05 12-01] 재생 조건별 SLAM 결과를 기준(base1)과 비교(읽기만). 실차 기록이라 **참값이 없다** — 기준 재생과의 차이만 말한다.
- 처리 스캔 수(/pose 수), 마지막 map→odom, /pose 궤적 차(시각 1 s 안의 짝), 지도 점유 칸의 일치(한 칸 여유).
- base1↔base2의 차이가 재생 자체의 흔들림이다. 조건의 차이가 이보다 크지 않으면 영향이라고 말하지 않는다.
사용: python3 -s -B compare.py out/base1 out/base2 out/late …"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage


def load(d):
    d = Path(d)
    r = json.loads((d / 'result.json').read_text())
    e = json.loads((d / 'events.json').read_text())
    z = np.load(d / 'map.npz')
    iy, ix = np.nonzero(z['data'] >= 65)
    cells = np.stack([ix + 0.5, iy + 0.5], 1) * float(z['res']) + z['origin']
    return r, e, cells, int((z['data'] >= 0).sum())


def overlap(a, b, res=0.05):
    """a의 점유 칸 중 b의 점유 칸이 한 칸(여유 7.5 cm) 안에 있는 비율."""
    if not len(a) or not len(b):
        return 0.0
    from scipy.spatial import cKDTree
    return float((cKDTree(b).query(a)[0] <= 0.075).mean())


def straightness(cells, radius=0.3):
    """참값 없는 **대리 지표**: 점유 칸 주변(반경 0.3 m)의 선 방향을 90°로 접었을 때의 모임 정도 R(0~1). 직각 건물이면 휘거나
    겹벽이 생길수록 낮아진다. 건물이 직각이 아니면 절대값은 의미가 없고, 같은 입력의 조건끼리만 비교한다."""
    from scipy.spatial import cKDTree
    tree = cKDTree(cells)
    angles = []
    for p in cells[::2]:
        near = cells[tree.query_ball_point(p, radius)]
        if len(near) < 6:
            continue
        w, v = np.linalg.eigh(np.cov((near - near.mean(0)).T))
        if w[0] < 0.15 * w[1]:                                   # 선 모양인 곳만
            angles.append(math.atan2(v[1, 1], v[0, 1]))
    if len(angles) < 50:
        return None
    return round(float(abs(np.exp(4j * np.array(angles)).mean())), 3), len(angles)


def trajectory_diff(base, other):
    a, b = np.array(base['poses']), np.array(other['poses'])
    if len(a) < 5 or len(b) < 5:
        return None
    j = np.clip(np.searchsorted(b[:, 0], a[:, 0]), 1, len(b) - 1)
    j = np.where(np.abs(b[j - 1, 0] - a[:, 0]) < np.abs(b[j, 0] - a[:, 0]), j - 1, j)
    ok = np.abs(b[j, 0] - a[:, 0]) <= 1.0
    if ok.sum() < 5:
        return None
    d = np.hypot(*(b[j[ok], 1:3] - a[ok, 1:3]).T)
    y = np.degrees(np.abs(np.angle(np.exp(1j * (b[j[ok], 3] - a[ok, 3])))))
    return {'pairs': int(ok.sum()), 'pos_rmse_m': round(float(np.sqrt((d ** 2).mean())), 3), 'pos_max_m': round(float(d.max()), 3),
            'yaw_rmse_deg': round(float(np.sqrt((y ** 2).mean())), 2), 'yaw_max_deg': round(float(y.max()), 2)}


def main(argv):
    base, _, bcells, _ = load(argv[0])
    for d in argv:
        r, e, cells, known = load(d)
        mo = r['map_odom'][-1] if r['map_odom'] else None
        print(json.dumps({'run': Path(d).name, 'cond': e['cond'], 'burst_fraction': e['burst_fraction'], 'delayed': e['delayed'],
                          'dropped': e['dropped'], 'of': e['total'], 'max_delay_s': round(e['max_delay'], 2),
                          'processed_scans': r['processed_scans'], 'known_cells': known, 'occupied': len(cells),
                          'final_map_odom': None if mo is None else [round(mo[1], 3), round(mo[2], 3), round(math.degrees(mo[3]), 2)],
                          'overlap_in_base': round(overlap(cells, bcells), 3), 'base_covered': round(overlap(bcells, cells), 3),
                          'wall_straightness': straightness(cells), 'vs_base': trajectory_diff(base, r)}, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1:])
