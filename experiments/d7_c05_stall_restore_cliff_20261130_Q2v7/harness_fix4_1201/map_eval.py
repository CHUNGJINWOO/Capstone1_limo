#!/usr/bin/env python3
"""[Claude-05 12-01] 저장 지도와 위치추정의 **참값 대비** 평가(읽기만, sim, ROS 없음). 서로 다른 것을 따로 낸다.

 ① 저장 시점 위치 오차   : cli_save/before.json의 map 자세 대 파일 시각의 참값(그때 정지했는지도 확인).
 ② 궤적 ATE·RPE         : gate가 본 map 자세 대 참값. ATE는 정렬 없이(절대)와 강체 정렬 뒤(모양) 둘 다. RPE는 참값 1 m 구간.
 ③ 벽 겹침(절대)        : 저장 지도의 점유 칸이 참값 LiDAR 높이 단면(벽·가구·상자)에서 0.10 m 안에 있는 비율·거리.
 ④ 전체 회전·이동       : 점유 칸을 강체 변환했을 때 겹침이 가장 큰 (dθ, dx, dy). 지도 **전체**가 돌아간 양.
 ⑤ 모양 왜곡            : ④의 변환 **뒤에도** 단면에서 벗어난 비율(겹벽·휘어짐). ④와 ⑤를 합쳐 말하지 않는다.
 ⑥ 단면 덮음            : 지도가 아는 영역의 참값 단면 점 중 0.15 m 안에 점유 칸이 있는 비율.
[좌표] map 좌표 = 참값(gt) 좌표라고 본다(SLAM 시작 자세 = 로봇 놓은 자리). ④가 0에 가까운 run이 이 가정의 근거다.
[주의] ③·⑤·⑥이 좋아도 로봇 위치는 크게 틀릴 수 있다(긴 벽을 따라 미끄러지면 벽 겹침은 그대로다: rv13). 저장 성공과 위치
정확성은 ①·②로 판단한다.
[한계] 저장 후 다시 불러온 지도 일치, loop closure 횟수, LiDAR–Depth 정합은 여기서 계산하지 않는다. ④는 탐색 범위
(±25°, ±3 m) 안의 최댓값이며, 긴 복도만 있는 지도에서는 이동 방향이 모호할 수 있다.
[저장 도구와의 관계] CLI SAVE_OK는 맞음 비율(hit ≥ 0.6) 하나로 정한다 = 방금 만든 지도와 방금 본 스캔의 자기 일치. 지도 밖의 기준이
아니다(Claude-06 확인, d25…/mapcheck). 참값은 sim에만 있다. 실차에는 출발점 복귀 뒤의 자세 차, 알려진 거리·벽 사이 치수 같은
지도 밖 기준이 필요하다(이 도구에는 없다).
[판정] '참값 판정'의 0.25 m·3°는 감사 보고서가 **제안**한 값이며 승인된 통과 기준이 아니다.
사용: nice -n 10 python3 -s -B map_eval.py <결과.json> <run 폴더> [...]"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
import run_data  # noqa: E402
import world_geom as W  # noqa: E402

LIDAR_Z = (0.150, 0.172)        # [m] 모의 LiDAR 높이(바닥에서 약 0.161) 단면
POS_LIMIT_M, YAW_LIMIT_DEG = 0.25, 3.0
ON_WALL_M = 0.10
MIN_FIT_CELLS = 100             # 이보다 적으면 전체 회전·왜곡을 계산하지 않는다
SAVE_STILL_S = 5.0              # [s] before.json을 쓰기 전 이 시간 동안의 참값 이동을 본다(자세를 읽은 시각은 파일 시각보다 몇 초 앞)
FINE = 0.01                     # 참값 거리장 해상도


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Truth:
    """참값 선분 → 거리장(1 cm). 단면은 world에서, 상자는 run마다 더한다."""

    def __init__(self, segments, pad=5.0):
        self.segments = segments
        xy = segments.reshape(-1, 2)
        self.origin = xy.min(0) - pad
        size = np.ceil((xy.max(0) + pad - self.origin) / FINE).astype(int) + 1
        grid = np.ones((size[1], size[0]), bool)
        pts = []
        for ax, ay, bx, by in segments:
            n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / (FINE / 2))))
            t = np.linspace(0, 1, n + 1)
            pts.append(np.stack([ax + t * (bx - ax), ay + t * (by - ay)], 1))
        self.points = np.concatenate(pts)
        ij = np.round((self.points - self.origin) / FINE).astype(int)
        grid[ij[:, 1], ij[:, 0]] = False
        self.field = ndimage.distance_transform_edt(grid) * FINE

    def distance(self, xy):
        ij = np.round((xy - self.origin) / FINE).astype(int)
        h, w = self.field.shape
        inside = (ij[:, 0] >= 0) & (ij[:, 0] < w) & (ij[:, 1] >= 0) & (ij[:, 1] < h)
        out = np.full(len(xy), 9.0)
        out[inside] = self.field[ij[inside, 1], ij[inside, 0]]
        return out


def read_map(folder, stem):
    """(점유 칸 중심 (N,2), 알려진 칸 bool 격자(아래가 0행), 해상도, 원점)."""
    meta = yaml.safe_load((folder / (stem + '.yaml')).read_text())
    raw = (folder / meta['image']).read_bytes()
    head = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', raw)
    if not head:
        raise ValueError('PGM 머리말을 읽을 수 없다')
    w, h = int(head.group(1)), int(head.group(2))
    img = np.frombuffer(raw[head.end():head.end() + w * h], np.uint8).reshape(h, w)[::-1]
    occupancy = (255 - img.astype(float)) / 255
    occupied = occupancy > meta.get('occupied_thresh', 0.65)
    known = occupied | (occupancy < meta.get('free_thresh', 0.196))
    res, origin = float(meta['resolution']), np.array(meta['origin'][:2], float)
    if abs(float(meta['origin'][2])) > 1e-9:
        raise ValueError('회전된 원점')
    iy, ix = np.nonzero(occupied)
    return np.stack([ix + 0.5, iy + 0.5], 1) * res + origin, known, res, origin


def transform(xy, dth, dx, dy):
    c, s = math.cos(dth), math.sin(dth)
    return np.stack([c * xy[:, 0] - s * xy[:, 1] + dx, s * xy[:, 0] + c * xy[:, 1] + dy], 1)


def best_fit(truth, cells):
    """겹침 점수(0.3 m에서 자른 거리의 평균)가 가장 작은 (dθ, dx, dy). 거친 격자 → 좁혀 가기."""
    if len(cells) > 700:
        cells = cells[np.linspace(0, len(cells) - 1, 700).astype(int)]

    def score(p):
        return float(np.minimum(truth.distance(transform(cells, *p)), 0.3).mean())

    coarse = []
    for deg in range(-25, 26, 1):
        r = transform(cells, math.radians(deg), 0, 0)
        shifts = np.arange(-3.0, 3.01, 0.1)
        for dx in shifts:
            moved = np.repeat((r + [dx, 0])[None], len(shifts), 0)
            moved[:, :, 1] += shifts[:, None]
            d = np.minimum(truth.distance(moved.reshape(-1, 2)), 0.3).reshape(len(shifts), -1).mean(1)
            k = int(d.argmin())
            coarse.append((float(d[k]), (math.radians(deg), float(dx), float(shifts[k]))))
    coarse.sort(key=lambda c: c[0])
    best_s, best = coarse[0]
    for cand_s, cand in [(score((0.0, 0.0, 0.0)), (0.0, 0.0, 0.0))] + coarse[:30]:
        p, s = cand, score(cand)
        for step_a, step_t in ((0.5, 0.05), (0.2, 0.02), (0.1, 0.01), (0.05, 0.005)):
            moved = True
            while moved:
                moved = False
                for k, delta in ((0, math.radians(step_a)), (1, step_t), (2, step_t)):
                    for sign in (1, -1):
                        q = list(p)
                        q[k] += sign * delta
                        t = score(q)
                        if t < s - 1e-6:
                            p, s, moved = tuple(q), t, True
        if s < best_s:
            best_s, best = s, p
    return best


def on_wall(truth, cells):
    d = truth.distance(cells)
    return {'on_wall_fraction': round(float((d <= ON_WALL_M).mean()), 3), 'median_m': round(float(np.median(d)), 3),
            'p95_m': round(float(np.percentile(d, 95)), 3)}


def coverage(truth, cells, known, res, origin, fit=None):
    """지도가 아는 영역의 참값 단면 점 중 0.15 m 안에 점유 칸이 있는 비율(절대 좌표)."""
    pts = truth.points[::10]
    ij = np.floor((pts - origin) / res).astype(int)
    grown = ndimage.binary_dilation(known, iterations=1)
    h, w = known.shape
    inside = (ij[:, 0] >= 0) & (ij[:, 0] < w) & (ij[:, 1] >= 0) & (ij[:, 1] < h)
    pts, ij = pts[inside], ij[inside]
    pts = pts[grown[ij[:, 1], ij[:, 0]]]
    if not len(pts) or not len(cells):
        return None
    from scipy.spatial import cKDTree
    if fit is not None:
        cells = transform(cells, *fit)
    return round(float((cKDTree(cells).query(pts)[0] <= 0.15).mean()), 3)


def gt_at(arr, t):
    i = int(np.clip(np.searchsorted(arr[:, 0], t), 1, len(arr) - 1))
    a, b = arr[i - 1], arr[i]
    f = 0.0 if b[0] == a[0] else float(np.clip((t - a[0]) / (b[0] - a[0]), 0, 1))
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * wrap(b[3] - a[3])


def trajectory(run, arr, window):
    est, ref = [], []
    for line in (run / 'driver_topics.jsonl').read_text().splitlines():
        j = json.loads(line)
        if j.get('topic') != 'gate':
            continue
        loc = j['data'].get('localization') or {}
        if not loc.get('ok') or not loc.get('pose'):
            continue
        t = j['t'] - float(loc.get('age_s') or 0.0)
        if window and not (window[0] <= t <= window[1]):
            continue
        if not arr[0, 0] <= t <= arr[-1, 0]:
            continue
        est.append(loc['pose'])
        ref.append(gt_at(arr, t))
    if len(est) < 20:
        return {'status': 'NO_DATA', 'samples': len(est)}
    est, ref = np.array(est), np.array(ref)
    err = np.hypot(*(est[:, :2] - ref[:, :2]).T)
    yaw = np.array([wrap(a - b) for a, b in zip(est[:, 2], ref[:, 2])])
    mu_e, mu_r = est[:, :2].mean(0), ref[:, :2].mean(0)
    u, _, vt = np.linalg.svd((est[:, :2] - mu_e).T @ (ref[:, :2] - mu_r))
    rot = (u @ np.diag([1, np.sign(np.linalg.det(u @ vt))]) @ vt).T
    aligned = (est[:, :2] - mu_e) @ rot.T + mu_r
    residual = np.hypot(*(aligned - ref[:, :2]).T)
    travel = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(ref[:, :2], axis=0).T))])
    rpe_t, rpe_y, i = [], [], 0
    while True:
        j = int(np.searchsorted(travel, travel[i] + 1.0))
        if j >= len(travel):
            break
        rel = []
        for p in (est, ref):
            d = p[j, :2] - p[i, :2]
            c, s = math.cos(-p[i, 2]), math.sin(-p[i, 2])
            rel.append((c * d[0] - s * d[1], s * d[0] + c * d[1], wrap(p[j, 2] - p[i, 2])))
        rpe_t.append(math.hypot(rel[0][0] - rel[1][0], rel[0][1] - rel[1][1]))
        rpe_y.append(abs(math.degrees(wrap(rel[0][2] - rel[1][2]))))
        i = j
    rms = lambda v: round(float(np.sqrt(np.mean(np.square(v)))), 3)
    return {'status': 'OK', 'samples': len(est), 'travel_m': round(float(travel[-1]), 2),
            'ate_abs_rmse_m': rms(err), 'ate_abs_max_m': round(float(err.max()), 3),
            'ate_aligned_rmse_m': rms(residual), 'align_rot_deg': round(math.degrees(math.atan2(rot[1, 0], rot[0, 0])), 2),
            'yaw_rmse_deg': rms(np.degrees(yaw)), 'rpe_segments': len(rpe_t),
            'rpe_1m_rmse_m': rms(rpe_t) if rpe_t else None, 'rpe_1m_max_m': round(max(rpe_t), 3) if rpe_t else None,
            'rpe_1m_yaw_rmse_deg': rms(rpe_y) if rpe_y else None}


def save_error(run, arr):
    f = run / 'cli_save/before.json'
    log = run / 'cli_save.log'
    line = log.read_text(errors='replace').strip().split('\n')[-1] if log.is_file() else ''
    cli = 'SAVE_OK' if line.startswith('SAVE_OK') else 'SAVE_FAIL' if line.startswith('SAVE_FAIL') else 'NONE'
    hit = re.search(r'hit=([\d.]+)', line)
    out = {'cli': cli, 'cli_hit': float(hit.group(1)) if hit else None}
    if not f.is_file():
        return dict(out, status='NO_DATA')
    b = json.loads(f.read_text())
    # 저장 도구가 SAVE_OK 판정에 쓰지 않은 같은 측정의 절대 판정(지도와 방금 스캔의 대조)도 함께 남긴다.
    out.update(abs_alignment=b.get('alignment'), abs_pass=b.get('pass'), abs_search_diff_m=b.get('diff_m'))
    when = f.stat().st_mtime
    recent = arr[(arr[:, 0] >= when - SAVE_STILL_S) & (arr[:, 0] <= when)]
    if not len(recent) or when > arr[-1, 0] + 1.0:
        return dict(out, status='NO_GT_AT_SAVE')
    moved = float(np.hypot(recent[:, 1] - recent[-1, 1], recent[:, 2] - recent[-1, 2]).max())
    x, y, yaw = gt_at(arr, when)
    pos = math.hypot(b['tf_pose'][0] - x, b['tf_pose'][1] - y)
    ang = abs(math.degrees(wrap(math.radians(b['tf_pose'][2]) - yaw)))
    return dict(out, status='OK' if moved <= 0.02 else 'MOVING_AT_SAVE', pos_err_m=round(pos, 3), yaw_err_deg=round(ang, 2),
                moved_before_save_m=round(moved, 4),
                truth_verdict='WITHIN' if pos <= POS_LIMIT_M and ang < YAW_LIMIT_DEG else 'EXCEEDS')


def evaluate(run, world_segments, cache):
    gt, why = J.read_gt(run / 'gt.csv')
    origin = W.run_origin(run)
    out = {'run': '%s/%s' % (run.parent.parent.name, run.name)}
    if gt is None or origin is None:
        return dict(out, status='NO_GT:%s' % (why or 'NO_ORIGIN'))
    arr = np.array([r[:4] for r in gt])
    out['save'] = save_error(run, arr)
    try:
        out['trajectory'] = trajectory(run, arr, run_data.window(run))
    except (OSError, ValueError, KeyError) as e:
        out['trajectory'] = {'status': 'NO_DATA:%s' % type(e).__name__}
    folder, stem = (run / 'cli_save', 'map') if (run / 'cli_save/map.yaml').is_file() else (run / 'maps', 'd5_final_map')
    try:
        cells, known, res, m_origin = read_map(folder, stem)
    except (OSError, ValueError, KeyError) as e:
        return dict(out, map={'status': 'NO_MAP:%s' % type(e).__name__})
    key = (world_segments['world_sha256'], origin)
    if key not in cache:
        cache[key] = W.band_segments(world_segments, origin, *LIDAR_Z)[0]
    found, _ = run_data.boxes(run)
    from geom2d import box_segments
    segments = np.concatenate([cache[key]] + [box_segments(xy[0], xy[1], half) for _, xy, half, _, _ in found])
    truth = Truth(segments)
    if len(cells) < MIN_FIT_CELLS:                 # 점유 칸이 거의 없으면(출발 직후 저장) 강체 맞춤은 아무 곳에나 붙는다
        out['map'] = {'status': 'TOO_FEW_CELLS', 'source': stem, 'occupied_cells': int(len(cells)),
                      'absolute': on_wall(truth, cells) if len(cells) else None, 'boxes_in_truth': len(found)}
        return out
    fit = best_fit(truth, cells)
    fitted = transform(cells, *fit)
    out['map'] = {'status': 'OK', 'source': stem, 'occupied_cells': int(len(cells)), 'known_cells': int(known.sum()),
                  'absolute': on_wall(truth, cells),
                  'fit': {'dtheta_deg': round(math.degrees(fit[0]), 2), 'dx_m': round(fit[1], 3), 'dy_m': round(fit[2], 3)},
                  'after_fit': on_wall(truth, fitted),
                  'coverage_absolute': coverage(truth, cells, known, res, m_origin),
                  'boxes_in_truth': len(found)}
    return out


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    target = Path(sys.argv[1])
    if target.exists():
        sys.exit('덮어쓰지 않는다: %s' % target)
    repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
    worlds, used = W.Worlds(repo), {}
    cache, results = {}, []
    for r in sys.argv[2:]:
        world = worlds.for_run(Path(r).resolve())[0]
        used[world['world_sha256']] = {k: world[k] for k in ('excluded', 'meshes')}
        res = evaluate(Path(r).resolve(), world, cache)
        res['world_sha256'] = world['world_sha256']
        results.append(res)
        s, t, m = res.get('save') or {}, res.get('trajectory') or {}, res.get('map') or {}
        print(res['run'], res.get('status', ''), s.get('cli'), s.get('truth_verdict'), s.get('pos_err_m'), s.get('yaw_err_deg'),
              '| ATE', t.get('ate_abs_rmse_m'), t.get('ate_aligned_rmse_m'), '| wall', (m.get('absolute') or {}).get('on_wall_fraction'),
              (m.get('after_fit') or {}).get('on_wall_fraction'), (m.get('fit') or {}).get('dtheta_deg'), flush=True)
    target.write_text(json.dumps({'worlds': used,
                                  'limits': {'pos_m': POS_LIMIT_M, 'yaw_deg': YAW_LIMIT_DEG, 'status': 'proposed_not_approved'},
                                  'results': results}, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
