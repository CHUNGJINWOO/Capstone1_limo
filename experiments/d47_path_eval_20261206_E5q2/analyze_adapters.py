"""[d47] adapter·checkpoint 변형별 명령 응답과 평가기 결과(PLAN.md §3·§4 규칙 그대로). d48 평가 출력에도 같이 쓴다(CPU).

사용: /usr/bin/python3 -s -B analyze_adapters.py <평가 jsonl> <새 요약 json>
"""
import json
import math
import sys
from collections import defaultdict

import numpy as np

import common as K
from analyze_nl import DEST, bearing, direction, moved, stop_pos, stopped
from rows import Scene


def m0_respond(goal, w):
    """d44 M0 PLAN 의 명령별 방향 판정(m0_analyze.respond 와 같은 식)."""
    x, y, yaw = w[-1][0], w[-1][1], math.degrees(w[-1][2])
    if goal == 'Walk forward.':
        return x > 0.3 and abs(math.degrees(math.atan2(y, x))) <= 45
    if goal.startswith('Turn left'):
        return yaw > 20
    if goal.startswith('Turn right'):
        return yaw < -20
    return max(math.hypot(p[0], p[1]) for p in w) < 0.10 and abs(yaw) < 20


def main(src, out):
    rec = K.Record()
    jobs = {j['id']: j for j in json.loads((K.BIG / 'jobs_nl.json').read_text())['jobs']}
    scenes = {}
    models = defaultdict(lambda: {'m0a': defaultdict(list), 'nl': {}})
    nonfinite = defaultdict(int)
    for line in open(src):
        r = json.loads(line)
        if r.get('kind') == 'end' or r.get('set') not in ('m0a', 'nl'):
            continue
        nonfinite[r['model']] += not r['finite']
        if r['set'] == 'm0a':
            models[r['model']]['m0a'][r['goal']].append((m0_respond(r['goal'], r['waypoints']), r['waypoints']))
        else:
            m = jobs[r['id']]['meta']
            models[r['model']]['nl'][(m['scene'], m['cmd'], r['seed'])] = (r['waypoints'], m)
    result = {}
    for name, data in models.items():
        out_m = {'nonfinite': nonfinite[name],
                 'm0a': {g: f'{sum(a for a, _ in v)}/{len(v)}' for g, v in sorted(data['m0a'].items())},
                 'm0a_total': sum(a for v in data['m0a'].values() for a, _ in v)}
        rows = []
        for (s, c, seed), (w, m) in data['nl'].items():
            if s not in scenes:
                scenes[s] = Scene(rec, m['t_obs']['wall_epoch'])
            ev = scenes[s].row(w)
            side = K.SCENES[s][1] if c in (0, 2, 3, 4, 5, 6) else K.SCENES[s][4] if c in (10, 11) else None
            rows.append({'s': s, 'c': c, 'seed': seed, 'w': w, 'side': side, 'dir': None if side is None else direction(w, side),
                         'stop': stopped(w), 'stop_pos': stop_pos(w), 'verdict': ev['verdict'], 'near': ev['old_near']})
        if rows:
            def count(cmds, key, side=None):
                v = [r[key] for r in rows if r['c'] in cmds and (side is None or r['side'] in side)]
                return f'{sum(bool(x) for x in v)}/{len(v)}'
            by = {(r['s'], r['c'], r['seed']): r for r in rows}
            shift = [(r['w'] and bearing(r['w']) - bearing(by[(r['s'], 0, r['seed'])]['w'])) * (1 if r['side'] == 'L' else -1)
                     for r in rows if r['c'] in DEST and r['side'] in ('L', 'R')]
            pair_ok = pair_rev = total = 0
            for ca, cb in ((2, 10), (3, 11)):
                for s in range(12):
                    a_side, b_side = K.SCENES[s][1], K.SCENES[s][4]
                    if a_side == b_side:
                        continue
                    for seed in range(3):
                        a, b = by[(s, ca, seed)], by[(s, cb, seed)]
                        order = {'L': 0, 'C': 1, 'R': 2}
                        left, right = (a, b) if order[a_side] < order[b_side] else (b, a)
                        diff = bearing(left['w']) - bearing(right['w'])
                        total += 1; pair_ok += diff >= 10; pair_rev += diff <= -10
            dest_eval = [r for r in rows if r['c'] in (0,) + DEST]
            out_m.update({
                'dir_general_c0': count((0,), 'dir'), 'dir_dest_c2_4': count(DEST, 'dir'),
                'dir_dest_L': count(DEST, 'dir', 'L'), 'dir_dest_R': count(DEST, 'dir', 'R'), 'dir_dest_C': count(DEST, 'dir', 'C'),
                'dir_alt_c10_11': count((10, 11), 'dir'), 'dir_all': count((0, 2, 3, 4, 5, 6, 10, 11), 'dir'),
                'dest_shift_toward_deg_median': round(float(np.median(shift)), 2),
                'pairs_distinguished': f'{pair_ok}/{total}', 'pairs_reversed': f'{pair_rev}/{total}',
                'stop_c7_9': count((7, 8, 9), 'stop'), 'stop_pos_c7_9': count((7, 8, 9), 'stop_pos'),
                'moved_c0_median_m': round(float(np.median([moved(r['w']) for r in rows if r['c'] == 0])), 3),
                'eval_c0_c2_4': {k: sum(r['verdict'] == k for r in dest_eval) for k in ('VALID', 'REJECT_COLLISION', 'REJECT_UNOBSERVED', 'REJECT_KINEMATIC', 'UNEVALUABLE')},
                'old_near_c0_c2_4': sum(bool(r['near']) for r in dest_eval)})
            spread = []
            for s in range(12):
                for c in range(12):
                    g = [by[(s, c, k)]['w'] for k in range(3) if (s, c, k) in by]
                    if len(g) == 3:
                        spread.append(max(math.dist(a[-1][:2], b[-1][:2]) for a in g for b in g))
            out_m['seed_spread_end_median_m'] = round(float(np.median(spread)), 3)
        result[name] = out_m
        print(name, out_m['m0a_total'], out_m.get('dir_all'), out_m.get('stop_c7_9'), out_m.get('eval_c0_c2_4', {}).get('REJECT_COLLISION'), flush=True)
    with open(out, 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)


main(*sys.argv[1:3])
