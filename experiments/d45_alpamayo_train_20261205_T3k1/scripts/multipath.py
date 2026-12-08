"""[d45] 다중 seed 경로 후보의 오프라인 선별(Phase 10). 실차·ROS·모터와 연결하지 않는다.

각 LIMO 12-04 관측에서 후보 N개를 한 번의 packed 배치로 만들고, 같은 시각의 LiDAR로 검사한다.
  - 형식: finite, 이웃 점 0.75 m 이하, 후진(-0.10 m) 없음
  - 차체 swept footprint: 0.322 x 0.220 m 직사각형(+여유 0.03 m)을 꺾은선을 따라 (x,y,yaw 보간) 이동시키며
    LiDAR 점이 안에 들어오면 COLLISION
  - 관측 불가: 경로 중심점이 LiDAR 광선 거리보다 멀거나(가려짐) 그 방향에 반사가 없으면 UNKNOWN.
    UNKNOWN 비율이 20%를 넘으면 거절(모르는 곳을 빈 곳으로 취급하지 않는다)
  - 모든 후보가 거절되면 NO_SAFE_CANDIDATE: 아무것도 내보내지 않는다
LiDAR는 유리·낮은 물체를 놓칠 수 있으므로 '통과'는 안전 증거가 아니다. costmap은 쓰지 않았다.

사용: python multipath.py OUT.json BAG_EXTRACT.json --cache limo_single=DIR --cache limo_episode=DIR [--adapter 이름=경로] [--n 16]
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import torch
from safetensors import safe_open

import d45lib as L
import guard
from train import read_index

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'd44_alpamayo_20261205_A7r1' / 'scripts'))
import analyze as A44  # noqa: E402

HALF_L, HALF_W, MARGIN = 0.161, 0.110, 0.03
UNKNOWN_LIMIT = 0.2


def densify(w, step=0.03):
    """원점 -> 8점을 0.03 m 이하 간격의 (x, y, yaw) 자세열로 보간."""
    poses = [(0.0, 0.0, 0.0)]
    prev = (0.0, 0.0, 0.0)
    for p in w:
        turn = math.remainder(p[2] - prev[2], 2 * math.pi)
        n = max(1, int(math.ceil(max(math.dist(prev[:2], p[:2]) / step, abs(turn) / 0.1))))
        poses += [(prev[0] + (p[0] - prev[0]) * k / n, prev[1] + (p[1] - prev[1]) * k / n, prev[2] + turn * k / n) for k in range(1, n + 1)]
        prev = p
    return poses


def collides(poses, points):
    for x, y, yaw in poses:
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in points:
            dx, dy = px - x, py - y
            if abs(c * dx + s * dy) <= HALF_L + MARGIN and abs(-s * dx + c * dy) <= HALF_W + MARGIN:
                return True
    return False


def unknown_fraction(poses, scan_row):
    _, _, _, a0, da, ranges = scan_row
    n, unknown = len(ranges), 0
    for x, y, _ in poses:
        if math.hypot(x, y) < 0.22:             # 현재 차체가 차지한 곳
            continue
        lx = x - A44.LASER_X
        angle, r = math.atan2(y, lx), math.hypot(lx, y)
        k = round(math.remainder(angle - (a0 + da * (n - 1) / 2), 2 * math.pi) / da + (n - 1) / 2)
        near = [ranges[j] for j in range(k - 1, k + 2) if 0 <= j < n and ranges[j] is not None]
        unknown += not near or min(near) < r
    outside = sum(math.hypot(x, y) >= 0.22 for x, y, _ in poses)
    return unknown / outside if outside else 0.0


def judge(w, scan_row, points):
    if not all(math.isfinite(v) for p in w for v in p):
        return 'NONFINITE', None
    pts = [(0.0, 0.0)] + [p[:2] for p in w]
    if max(math.dist(a, b) for a, b in zip(pts, pts[1:])) > 0.75 or min(p[0] for p in w) < -0.10:
        return 'FORM', None
    if scan_row is None:
        return 'NO_FRESH_SCAN', None
    poses = densify(w)
    if collides(poses, points):
        return 'COLLISION', None
    u = unknown_fraction(poses, scan_row)
    return ('UNKNOWN' if u > UNKNOWN_LIMIT else 'PASS'), round(u, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('bag')
    ap.add_argument('--cache', action='append', required=True)
    ap.add_argument('--adapter', action='append', default=[])
    ap.add_argument('--n', type=int, default=16)
    a = ap.parse_args()
    if Path(a.out).exists():
        sys.exit('출력이 이미 있음')
    bag = A44.Bag(a.bag)
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    models = [('B0', None)] + [tuple(s.split('=', 1)) for s in a.adapter]
    result = {'n': a.n, 'models': {}}
    for name, path in models:
        expert = L.CachedExpert(checkpoint)
        if path:
            with safe_open(path, framework='pt') as s:
                info = json.loads(s.metadata()['info'])
            L.add_lora(expert.expert, rank=info['rank'], alpha=info['alpha'])
            expert.expert.cuda()
            expert.requires_grad_(False)
            L.load_adapter(expert.expert, path)
        rows = []
        torch.cuda.reset_peak_memory_stats()
        for spec in a.cache:
            set_name, folder = spec.split('=', 1)
            for entry in read_index(folder):
                guard.check()
                item, meta = L.load_item(Path(folder) / f"{entry['id']}.safetensors")
                t = time.monotonic()
                prefix, next_position, action_inputs, _ = L.collate_items([item] * a.n, 'cuda')
                paths = expert.sample(prefix, next_position, action_inputs, seed=0).float().cpu().tolist()
                dt = time.monotonic() - t
                when = meta['job_meta']['t_obs']['wall_epoch']
                points, age = bag.scan_points(when)
                scan_row = None if points is None else bag.d['scan'][A44.bisect.bisect_right(bag.scan_t, when) - 1]
                verdicts = [judge(w, scan_row, points) for w in paths]
                kept = [w for w, (v, _) in zip(paths, verdicts) if v == 'PASS']
                ends = [(w[-1][0], w[-1][1]) for w in paths]
                mx, my = sum(e[0] for e in ends) / len(ends), sum(e[1] for e in ends) / len(ends)
                counts = {}
                for v, _ in verdicts:
                    counts[v] = counts.get(v, 0) + 1
                rows.append({'set': set_name, 'id': entry['id'], 'goal': meta['goal'], 'verdicts': counts, 'passed': len(kept),
                             'outcome': 'CANDIDATES' if kept else 'NO_SAFE_CANDIDATE', 'end_spread_rms_m': round(math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in ends) / len(ends)), 3),
                             'directions_all': {d: sum(L.direction_of(w) == d for w in paths) for d in ('straight', 'left', 'right', 'stop_or_other')},
                             'batch_s': round(dt, 3), 'paths': [[[round(v, 4) for v in p] for p in w] for w in paths], 'path_verdicts': [v for v, _ in verdicts]})
        total = {}
        for r in rows:
            for k, v in r['verdicts'].items():
                total[k] = total.get(k, 0) + v
        result['models'][name] = {'rows': rows, 'verdict_totals': total, 'moments': len(rows),
                                  'no_safe_candidate': sum(r['outcome'] == 'NO_SAFE_CANDIDATE' for r in rows),
                                  'batch_s_mean': round(sum(r['batch_s'] for r in rows) / len(rows), 3),
                                  'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3)}
        del expert
        torch.cuda.empty_cache()
        print(name, {k: v for k, v in result['models'][name].items() if k != 'rows'}, flush=True)
    Path(a.out).write_text(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
