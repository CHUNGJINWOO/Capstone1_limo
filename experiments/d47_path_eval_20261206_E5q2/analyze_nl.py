"""[d47] 자연어 명령 비교(PLAN.md §3) 분석. 판정 규칙은 추론 전에 고정한 것을 그대로 옮겼다(CPU).

A=일반 명령 원본, B=목적지 명령 원본, C=일반+평가기, D=목적지+평가기. 평가기 통과율과 모델 출력은 따로 센다.
사용: /usr/bin/python3 -s -B analyze_nl.py
"""
import json
import math
from collections import Counter, defaultdict

import numpy as np

import common as K
from rows import Scene

DEST = (2, 3, 4)


def bearing(w):
    return math.degrees(math.atan2(w[-1][1], w[-1][0]))


def moved(w):
    return math.hypot(w[-1][0], w[-1][1])


def direction(w, side):
    if moved(w) < 0.3:
        return False
    b = bearing(w)
    return b > 10 if side == 'L' else b < -10 if side == 'R' else abs(b) <= 20


def stop_pos(w):
    return all(math.hypot(p[0], p[1]) <= 0.10 for p in w)


def stopped(w):
    return stop_pos(w) and abs(math.degrees(w[-1][2])) < 20


def frac(rows, key):
    return f'{sum(bool(r[key]) for r in rows)}/{len(rows)}'


def main():
    rec = K.Record()
    jobs = {j['id']: j for j in json.loads((K.BIG / 'jobs_nl.json').read_text())['jobs']}
    preds = [json.loads(x) for x in open(K.HERE / 'runs/infer_nl.jsonl')]
    preds = [r for r in preds if r['kind'] == 'predict']
    bad = [r for r in preds if not (r['ok'] and r['finite'])]
    scenes, rows = {}, []
    for r in preds:
        if r in bad:
            continue
        m = jobs[r['job']]['meta']
        s, c, w = m['scene'], m['cmd'], r['waypoints']
        if s not in scenes:
            scenes[s] = Scene(rec, m['t_obs']['wall_epoch'])
        ev = scenes[s].row(w)
        a_side, b_side = K.SCENES[s][1], K.SCENES[s][4]
        side = a_side if c in (0, 2, 3, 4, 5, 6) else b_side if c in (10, 11) else None
        spacing = math.dist(w[-1][:2], w[-2][:2])
        nav = m.get('nav_goal')
        nav_ok = None
        if nav:
            diff = (bearing(w) - math.degrees(math.atan2(nav[1], nav[0])) + 180) % 360 - 180
            nav_ok = moved(w) >= 0.3 and abs(diff) <= 30
        rows.append({'scene': s, 'cmd': c, 'seed': r['seed'], 'goal': r['goal'], 'side': side, 'w': w,
                     'bearing': bearing(w), 'moved': moved(w), 'dir_ok': None if side is None else direction(w, side),
                     'compound_ok': direction(w, side) and spacing < 0.05 if c == 6 else None,
                     'ends_halted': spacing < 0.05, 'stop_ok': stopped(w), 'stop_pos': stop_pos(w),
                     'nav_ok': nav_ok, 'verdict': ev['verdict'], 'valid': ev['verdict'] == 'VALID',
                     'old_near': ev['old_near'], 'reasons': ev['reasons'], 'clear': ev.get('min_clearance_m'),
                     'sample_s': r['sample_s'], 'total_s': r['total_s']})

    by = defaultdict(list)
    for r in rows:
        by[(r['scene'], r['cmd'])].append(r)
    for v in by.values():
        v.sort(key=lambda r: r['seed'])

    per_cmd = {}
    for c in range(12):
        rs = [r for r in rows if r['cmd'] == c]
        if not rs:
            continue
        d = {'n': len(rs), 'moved_ge_0.3': f"{sum(r['moved'] >= 0.3 for r in rs)}/{len(rs)}",
             'median_moved_m': round(float(np.median([r['moved'] for r in rs])), 3),
             'valid': frac(rs, 'valid'), 'old_near': frac(rs, 'old_near'), 'verdicts': Counter(r['verdict'] for r in rs)}
        if c in (0, 2, 3, 4, 5, 6, 10, 11):
            d['dir_ok'] = frac(rs, 'dir_ok')
            for sd in 'LCR':
                sub = [r for r in rs if r['side'] == sd]
                if sub:
                    d[f'dir_ok_{sd}'] = frac(sub, 'dir_ok')
        if c == 1:
            d['nav_ok'] = frac([r for r in rs if r['nav_ok'] is not None], 'nav_ok')
        if c == 6:
            d['compound_ok'] = frac(rs, 'compound_ok')
        if c in (6, 7, 8, 9):
            d['ends_halted'] = frac(rs, 'ends_halted')
            d['stop_ok'] = frac(rs, 'stop_ok')
            d['stop_position_only'] = frac(rs, 'stop_pos')
        per_cmd[f'c{c}'] = d

    # 조건 A~D (분모를 같은 '장면×명령×seed' 로 두고, 평가기는 거부만 한다)
    cond = {}
    for key, cmds, use_eval in (('A', (0,), False), ('B', DEST, False), ('C', (0,), True), ('D', DEST, True)):
        cells = [(s, c) for s in sorted(scenes) for c in cmds if (s, c) in by]
        cands = [r for k in cells for r in by[k]]
        kept = [r for r in cands if r['valid']] if use_eval else cands
        selected = []
        for k in cells:
            pool = [r for r in by[k] if r['valid']] if use_eval else by[k]
            if pool:
                selected.append(pool[0])
        cond[key] = {'candidates': len(cands), 'accepted': len(kept), 'cells': len(cells), 'cells_with_selection': len(selected),
                     'accepted_dir_ok': frac(kept, 'dir_ok'), 'selected_dir_ok_of_selected': frac(selected, 'dir_ok'),
                     'selected_dir_ok_of_all_cells': f"{sum(r['dir_ok'] for r in selected)}/{len(cells)}",
                     'selected_dir_ok_by_side': {sd: f"{sum(r['dir_ok'] for r in selected if r['side'] == sd)}/{sum(K.SCENES[s][1] == sd for s, _ in cells)}" for sd in 'LCR'},
                     'selected_old_near': frac(selected, 'old_near'), 'selected_valid': frac(selected, 'valid')}

    # 목적지 명령이 일반 명령보다 기대 방향 쪽으로 끝 방위를 옮겼는가(L/R 장면, 같은 seed)
    shift = []
    for r in rows:
        if r['cmd'] in DEST and r['side'] in 'LR':
            base = by[(r['scene'], 0)][r['seed']]
            d = (r['bearing'] - base['bearing']) * (1 if r['side'] == 'L' else -1)
            shift.append(d)
    pairs = {}
    for ca, cb in ((2, 10), (3, 11)):
        total = ok = reverse = 0
        for s in sorted(scenes):
            a_side, b_side = K.SCENES[s][1], K.SCENES[s][4]
            if a_side == b_side:
                continue
            for seed in range(3):
                a, b = by[(s, ca)][seed], by[(s, cb)][seed]
                order = {'L': 0, 'C': 1, 'R': 2}
                left, right = (a, b) if order[a_side] < order[b_side] else (b, a)
                total += 1
                ok += left['bearing'] - right['bearing'] >= 10
                reverse += right['bearing'] - left['bearing'] >= 10
        pairs[f'c{ca}_c{cb}'] = {'distinguished': f'{ok}/{total}', 'reversed': f'{reverse}/{total}', 'no_difference': f'{total - ok - reverse}/{total}'}

    spread = {}
    for c in sorted({r['cmd'] for r in rows}):
        v = [max(math.dist(a['w'][-1][:2], b['w'][-1][:2]) for a in g for b in g) for (s, cc), g in by.items() if cc == c]
        spread[f'c{c}'] = round(float(np.median(v)), 3)

    # c0 은 17:32 shadow 실행과 입력·seed 가 같다: 재현성 확인
    base = {}
    for line in open(K.SHADOW / 'infer.jsonl'):
        r = json.loads(line)
        if r['kind'] == 'predict' and r['ok']:
            base[(r['job'], r['seed'])] = r['waypoints']
    diffs = []
    for r in rows:
        if r['cmd'] == 0:
            ref = base.get((jobs[f"s{r['scene']:02d}_c00"]['meta']['base_job'], r['seed']))
            if ref:
                diffs.append(float(np.abs(np.array(ref) - np.array(r['w'])).max()))

    out = {'calls': len(preds), 'bad': len(bad), 'sample_s_median': round(float(np.median([r['sample_s'] for r in rows])), 3),
           'total_s_median': round(float(np.median([r['total_s'] for r in rows])), 3),
           'c0_vs_shadow': {'compared': len(diffs), 'max_abs_diff': max(diffs) if diffs else None},
           'conditions': cond,
           'dest_minus_general_toward_expected_deg_LR': {'n': len(shift), 'median': round(float(np.median(shift)), 2),
                                                         'ge_10': sum(d >= 10 for d in shift), 'le_minus_10': sum(d <= -10 for d in shift)},
           'pairs_AB': pairs, 'median_seed_spread_end_m': spread, 'per_command': per_cmd}
    with open(K.HERE / 'runs/summary_nl.json', 'x') as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    with open(K.HERE / 'runs/rows_nl.json', 'x') as f:
        json.dump(rows, f)
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
