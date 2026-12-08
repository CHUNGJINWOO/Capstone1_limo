"""[d48/6g] manifest v1(limo1205_split_v1_20261206) 추가 검증(CPU, 읽기만). manifest 와 원본은 바꾸지 않는다.

원리
  - 분할 사이의 누수는 같은 파일만이 아니라 (1) 현재 영상 SHA, (2) 이력에 쓰인 과거 영상 SHA, (3) 벽시계 시간의 겹침
    (입력 이력의 시작 ~ 정답 마지막 점의 시각), (4) 32x18 축소상의 상관(거의 같은 장면) 네 가지로 따로 본다.
  - 같은 시간에 두 카메라(UVC, RGB-D)가 녹화했을 수 있으므로 녹화 이름이 달라도 시간 겹침을 센다.
  - 고유 시간은 녹화별 합이 아니라 모든 녹화를 합친 벽시계 합집합이다. '움직인 시간'은 EKF 속도로 가른다.
사용: (d45 env) python manifest_check.py <새 출력.json>
"""
import hashlib
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'phase6f'))
import data_audit7b as A      # noqa: E402

M1 = HERE.parent / 'phase6f/manifest_v1'
VAL = ('val_session', 'val_limited_time')


def union(intervals):
    total, end, merged = 0.0, None, []
    for a, b in sorted(intervals):
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return sum(b - a for a, b in merged), merged


def q(v):
    return None if not len(v) else [round(float(x), 4) for x in np.quantile(v, [0, .1, .5, .9, 1])]


def main(out):
    recs = [json.loads(x) for x in open(M1 / 'manifest.jsonl', encoding='utf-8')]
    result = {'manifest_sha256': hashlib.sha256((M1 / 'manifest.jsonl').read_bytes()).hexdigest()}
    sets = {(r['set'], r['episode'], r['row']): r for r in A.read_sets()}
    key = lambda r: (r['sample']['set'], r['sample']['episode_id'], r['sample']['row'])
    first_t = {}
    for r in recs:
        k = key(r)
        if r['sample']['row'] == 0:
            first_t[k[:2]] = r['t_start']
    for r in recs:
        s = sets[key(r)]
        r['_hist'] = set(s['history'])
        r['_thumb'] = s['thumb']
        a = first_t.get(key(r)[:2]) or r['t_start']
        r['_span'] = None if not r['t_start'] else (a, max(r['t_end'] or r['t_start'], r['t_start']))
    group = {n: [r for r in recs if r['split'] == n] for n in ('train', 'val_session', 'val_limited_time', 'excluded')}
    result['rows'] = {n: len(v) for n, v in group.items()}

    # 구성
    comp = {}
    for n, g in group.items():
        comp[n] = {'by_set': dict(Counter(r['sample']['set'] for r in g)),
                   'by_source_recording': dict(Counter(r['source_recording'] for r in g)),
                   'by_kind': dict(Counter(r['kind'] for r in g)),
                   'stop_rows_by_kind': dict(Counter(r['kind'] for r in g if r['supervision']['shape'] == 'stop_all_zero')),
                   'stop_rows_manual_cause_unknown': sum(r['supervision']['shape'] == 'stop_all_zero' and 'manual_stop_cause_unknown' in r['flags'] for r in g),
                   'odom_disagreement_rows': sum(any(f.startswith('odometry_disagreement') for f in r['flags']) for r in g),
                   'history_images': dict(sorted(Counter(len(r['_hist']) for r in g).items())),
                   'with_any_reason': dict(Counter(x.split(':')[0] for r in g for x in r['exclusion_reasons']))}
    result['composition'] = comp
    result['excluded_reason_combinations'] = dict(Counter(' + '.join(sorted({x.split(':')[0] for x in r['exclusion_reasons']})) for r in group['excluded']))
    result['excluded_only_by_command_contradiction'] = sum({x.split(':')[0] for x in r['exclusion_reasons']} == {'command_contradicts_waypoints'} for r in group['excluded'])
    result['excluded_by_set'] = dict(Counter(r['sample']['set'] for r in group['excluded']))

    # 분할 사이·안의 중복과 겹침
    cross = {}
    for a, b in (('train', 'val_session'), ('train', 'val_limited_time'), ('val_session', 'val_limited_time')):
        x, y = group[a], group[b]
        cur_x, cur_y = {r['image_sha256'] for r in x}, {r['image_sha256'] for r in y}
        hist_x, hist_y = set().union(*(r['_hist'] for r in x)), set().union(*(r['_hist'] for r in y))
        corr = np.stack([r['_thumb'] for r in y]) @ np.stack([r['_thumb'] for r in x]).T
        spans = [r['_span'] for r in x if r['_span']]
        overlapping = [r for r in y if r['_span'] and any(r['_span'][0] < e and s < r['_span'][1] for s, e in spans)]
        gaps = [min(max(s - r['_span'][1], r['_span'][0] - e, 0.0) for s, e in spans) for r in y if r['_span']]
        cross[f'{a}__{b}'] = {'current_image_exact': len(cur_x & cur_y), 'history_image_exact': len(hist_x & hist_y),
                              f'{b}_rows_near_ge_0.97': int((corr.max(1) >= .97).sum()), f'{b}_rows_near_ge_0.99': int((corr.max(1) >= .99).sum()),
                              f'{b}_rows_time_overlapping': len(overlapping), f'{b}_min_time_gap_s_q': q(gaps)}
    result['between_splits'] = cross
    within = {}
    for n in ('train',) + VAL:
        g = group[n]
        c = Counter(r['image_sha256'] for r in g)
        per_sha = defaultdict(set)
        for r in g:
            per_sha[r['image_sha256']].add(r['sample']['set'])
        within[n] = {'rows': len(g), 'unique_current_images': len(c), 'rows_sharing_current_image': sum(v for v in c.values() if v > 1),
                     'shared_between_sets': dict(Counter(' & '.join(sorted(v)) for v in per_sha.values() if len(v) > 1))}
    result['within_split'] = within

    # 고유 시간과 움직인 시간
    times, odo = A.B.ekf_samples()
    t = np.array(times)
    pose = np.array([[p[1][0], p[1][1], math.atan2(2 * (p[1][6] * p[1][5] + p[1][3] * p[1][4]), 1 - 2 * (p[1][4] ** 2 + p[1][5] ** 2))] for p in odo])

    def moving_seconds(merged):
        total = covered = 0.0
        for a, b in merged:
            grid = np.arange(a, b, 0.5)
            for s in grid:
                e = min(s + 0.5, b)
                i, j = np.searchsorted(t, s), np.searchsorted(t, e)
                if j >= len(t) or i >= j or t[i] - s > 0.2:
                    continue
                dt = t[j] - t[i]
                v = math.hypot(*(pose[j, :2] - pose[i, :2])) / dt
                w = abs(math.degrees(math.remainder(pose[j, 2] - pose[i, 2], 2 * math.pi))) / dt
                covered += e - s
                total += (e - s) * (v > 0.02 or w > 3)
        return {'moving_s': round(total, 1), 'ekf_covered_s': round(covered, 1)}

    clock = {}
    for n in ('train',) + VAL:
        g = [r for r in group[n] if r['_span'] and r['t_end'] and r['t_end'] > r['t_start']]
        label, merged = union([(r['t_start'], r['t_end']) for r in g])
        per = defaultdict(list)
        for r in g:
            per[r['source_recording']].append((r['t_start'], r['t_end']))
        by_kind = defaultdict(list)
        for r in g:
            by_kind[r['kind']].append((r['t_start'], r['t_end']))
        clock[n] = {'label_wallclock_union_s': round(label, 1), 'sum_of_per_recording_unions_s': round(sum(union(v)[0] for v in per.values()), 1),
                    'sum_of_row_label_s': round(sum(r['t_end'] - r['t_start'] for r in g), 1),
                    'union_by_kind_s': {k: round(union(v)[0], 1) for k, v in by_kind.items()}, **moving_seconds(merged)}
    result['unique_time'] = clock

    # 입력 이력·정답 규격: 행 사이 간격은 앞 행의 첫 waypoint 이다
    spec = defaultdict(lambda: {'step_m': [], 'step_yaw_deg': []})
    for r in recs:
        if r['supervision']['shape'] == 'stop_all_zero':
            continue
        w = r['waypoints']
        w = np.array(w, float).reshape(8, 3)
        spec[r['sample']['set']]['step_m'].append(math.hypot(w[0, 0], w[0, 1]))
        spec[r['sample']['set']]['step_yaw_deg'].append(abs(math.degrees(w[0, 2])))
    result['first_waypoint_step'] = {k: {'rows': len(v['step_m']), 'm_q': q(v['step_m']), 'yaw_deg_q': q(v['step_yaw_deg']),
                                         'in_place_share': round(float(np.mean((np.array(v['step_m']) < 0.05) & (np.array(v['step_yaw_deg']) > 5))), 3)}
                                     for k, v in spec.items()}

    gz = [json.loads(x) for x in open(M1 / 'gazebo_val_exclusions.jsonl')]
    ids = defaultdict(set)
    for r in gz:
        ids[r['exclude'] or 'kept'].add((r['episode_id'], r['row']))
    result['gazebo_val'] = {'rows': len(gz), 'unique_ids': len({(r['episode_id'], r['row']) for r in gz}),
                            'counts': {k: len(v) for k, v in ids.items()},
                            'pairwise_intersections': {f'{a} & {b}': len(ids[a] & ids[b]) for a in ids for b in ids if a < b},
                            'near_group_corr_range': q([r['max_thumb_corr'] for r in gz if r['exclude'] == 'near_duplicate_ge_0.99']),
                            'all_rows_corr_ge_0.99_including_exact': sum(r['max_thumb_corr'] >= .99 for r in gz)}
    with open(out, 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    print(json.dumps(result, ensure_ascii=False, indent=1))


main(sys.argv[1])
