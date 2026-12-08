#!/usr/bin/env python3
"""합성 2D 장면(정답 자세를 아는)에서 Scan-to-Map 정합 비교. 사용: synth2d.py <새 출력 json> [반복수]

학습 메모
  * 장면은 선분이다. 지도는 실차 저장 지도처럼 0.05 m 격자의 '점유 칸 중심'으로 만들고, 스캔은 정확한 선분에 광선을 쏜다.
  * 정답을 알기 때문에 여기의 오차는 정확도라고 부를 수 있다. 단 합성 장면에 한정한다.
  * 동적 장애물: 정해진 비율의 연속 빔을 지도에 없는 가까운 물체로 바꾼다(사람이 가린 상황).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import reg2d  # noqa: E402

RES = 0.05
SHIFT = 0.0


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def scene(name):
    if name == 'room':
        return box(-3, -2.5, 4, 2.5) + box(1.2, 0.8, 2.0, 1.4) + box(-2.0, -1.8, -1.4, -0.9) + [(0.3, 2.5, 0.3, 1.7)]
    if name == 'corridor':                     # 끝이 시야(8 m) 밖인 평행 벽: 길이 방향 퇴화
        return [(-30, -1.0, 30, -1.0), (-30, 1.0, 30, 1.0)]
    if name == 'corridor_doors':               # 문 홈 0.15 m 가 2.4 m 마다: 약한 길이 방향 정보
        s = []
        for y in (-1.0, 1.0):
            out = y + math.copysign(0.15, y)
            x = -30.0
            while x < 30:
                s += [(x, y, x + 1.5, y), (x + 1.5, y, x + 1.5, out), (x + 1.5, out, x + 2.4, out), (x + 2.4, out, x + 2.4, y)]
                x += 2.4
        return s
    raise ValueError(name)


def map_points(segs):
    cells = set()
    for x0, y0, x1, y1 in segs:
        n = int(math.hypot(x1 - x0, y1 - y0) / (RES / 4)) + 1
        for t in np.linspace(0, 1, n):
            cells.add((int(math.floor((x0 + t * (x1 - x0)) / RES)), int(math.floor((y0 + t * (y1 - y0)) / RES))))
    return (np.array(sorted(cells)) + 0.5) * RES


def scan(segs, pose, rng, dyn=0.0):
    """LIMO LiDAR 비슷하게: ±110°, 240빔, 최대 8 m, 거리 잡음 1 cm. 반환: base 좌표 점(laser 는 base 앞 0.103 m)."""
    x, y, yaw = pose
    lx, ly = x + 0.103 * math.cos(yaw), y + 0.103 * math.sin(yaw)
    ang = np.linspace(-1.9199, 1.9199, 240)
    d = np.stack([np.cos(ang + yaw), np.sin(ang + yaw)], 1)
    S = np.array(segs, float)
    a, e = S[:, :2], S[:, 2:] - S[:, :2]
    w = a - np.array([lx, ly])
    den = d[:, 0, None] * e[None, :, 1] - d[:, 1, None] * e[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den
        u = (w[None, :, 0] * d[:, 1, None] - w[None, :, 1] * d[:, 0, None]) / den
    t[~((t > 0) & (u >= 0) & (u <= 1))] = np.inf
    r = t.min(1)
    if dyn > 0:
        left = int(dyn * 240)
        while left > 0:
            w_ = min(left, int(rng.integers(12, 30)))
            s = int(rng.integers(0, 240 - w_))
            r[s:s + w_] = np.minimum(r[s:s + w_], rng.uniform(0.4, 1.5) + np.linspace(0, rng.uniform(-0.15, 0.15), w_))
            left -= w_
    ok = np.isfinite(r) & (r < 8.0)
    r = r[ok] + rng.normal(0, 0.01, ok.sum())
    return np.stack([0.103 + r * np.cos(ang[ok]), r * np.sin(ang[ok])], 1)


LEVELS = [(0.05, 2), (0.15, 5), (0.30, 10), (0.50, 20), (1.00, 45)]


def run(trials):
    out = []
    for name in ('room', 'corridor', 'corridor_doors'):
        # SHIFT: 벽을 격자선(최악, 반 칸 치우침 0.035 m)에 둘지 칸 중심(0)에 둘지. 실차 지도는 그 사이 어딘가다.
        segs = [(a + SHIFT, b + SHIFT, c + SHIFT, d + SHIFT) for a, b, c, d in scene(name)]
        tgt = reg2d.Target(map_points(segs))
        conds = [(lv, 0.0) for lv in LEVELS] + [((0.15, 5), 0.2), ((0.15, 5), 0.4)]
        for (dm, dd), dyn in conds:
            rows = {m: [] for m in reg2d.METHODS}
            for k in range(trials):
                rng = np.random.default_rng(1000 * k + int(dm * 100) + int(dyn * 10))
                if name == 'room':
                    gt = (rng.uniform(-0.8, 0.8), rng.uniform(-0.6, 0.4), rng.uniform(-math.pi, math.pi))
                else:
                    gt = (rng.uniform(-1.2, 1.2), rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3) + (math.pi if k % 2 else 0))
                src = scan(segs, gt, rng, dyn)
                th = rng.uniform(-math.pi, math.pi)
                init = (gt[0] + dm * math.cos(th), gt[1] + dm * math.sin(th), reg2d.wrap(gt[2] + math.radians(dd) * rng.choice([-1, 1])))
                for m in reg2d.METHODS:
                    g = reg2d.register(m, src, tgt, init)
                    ex, ey = g['pose'][0] - gt[0], g['pose'][1] - gt[1]
                    along = abs(ex)                                  # 복도 길이 방향 = x
                    rows[m].append((math.hypot(ex, ey), abs(ey), along, abs(math.degrees(reg2d.wrap(g['pose'][2] - gt[2]))), g['ms'], g['iters'], g['lam_min']))
            for m, v in rows.items():
                a = np.array(v)
                ok = (a[:, 0] < 0.05) & (a[:, 3] < 1.0)
                lat_ok = (a[:, 1] < 0.05) & (a[:, 3] < 1.0)
                out.append(dict(scene=name, init_m=dm, init_deg=dd, dynamic=dyn, method=m, n=len(a),
                                success=round(float(ok.mean()), 3), success_lateral_yaw=round(float(lat_ok.mean()), 3),
                                err_m_p50_p95=[round(float(q), 3) for q in np.percentile(a[:, 0], (50, 95))],
                                along_m_p50=round(float(np.median(a[:, 2])), 3), lateral_m_p50=round(float(np.median(a[:, 1])), 3),
                                yaw_deg_p50=round(float(np.median(a[:, 3])), 2), ms_p50=round(float(np.median(a[:, 4])), 1),
                                iters_p50=float(np.median(a[:, 5])), lam_min_p50=round(float(np.median(a[:, 6])), 3)))
    return out


if __name__ == '__main__':
    dst = Path(sys.argv[1])
    if len(sys.argv) > 3:
        SHIFT = float(sys.argv[3])
    res = run(int(sys.argv[2]) if len(sys.argv) > 2 else 40)
    with open(dst, 'x') as f:
        json.dump(res, f, indent=0)
    for r in res:
        print(r['scene'], r['init_m'], r['init_deg'], r['dynamic'], r['method'], 'ok', r['success'], 'latyaw', r['success_lateral_yaw'],
              'err', r['err_m_p50_p95'], 'along', r['along_m_p50'], 'ms', r['ms_p50'], 'it', r['iters_p50'], 'lam', r['lam_min_p50'])
