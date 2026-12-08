"""[d47] 17:32 후보 219개를 같은 센서 증거로 A(원본)/B(0.22 m 검사)/C(swept 평가기)/D(C+목표 점수) 비교한다(CPU).

충돌 검사 통과율은 '이 센서 기록에서 거부 사유가 없었다'는 뜻이며 실제 안전 주행 성공률이 아니다.
사용: /usr/bin/python3 -s -B analyze_219.py
"""
import json
import math
from collections import Counter

import numpy as np

import common as K
from rows import Scene, P


def pct(v, q):
    return round(float(np.percentile(v, q)), 3) if len(v) else None


def main():
    rec = K.Record()
    pred = {}
    for line in open(K.SHADOW / 'infer.jsonl'):
        r = json.loads(line)
        if r['kind'] == 'predict' and r['ok']:
            pred.setdefault(r['job'], []).append(r)
    steps = K.shadow_steps()
    variants = {'main': (P.Config(), False), 'strict_now_scan': (P.Config(free_memory=0.0), False),
                'static_map_free': (P.Config(), True), 'no_margin': (P.Config(margin=0.0), False)}
    out, detail = {}, []
    for name, (cfg, static) in variants.items():
        scenes = []
        for job in steps:
            t = job['meta']['t_obs']['wall_epoch']
            sc = Scene(rec, t, cfg)
            if static:
                sc.snap = rec.snapshot(t, cfg, static=True)
            rs = sorted(pred[job['id']], key=lambda r: r['seed'])
            rows = [sc.row(r['waypoints']) for r in rs]
            ctrl = {k: sc.row(w) for k, w in (('driven', rec.future_path(t)), ('nav2_plan', rec.plan_path(t))) if w}
            scenes.append({'job': job['id'], 't': t, 'goal': sc.goal, 'rows': rows, 'ctrl': ctrl,
                           'waypoints': [r['waypoints'] for r in rs]})
        flat = [r for s in scenes for r in s['rows']]
        v = Counter(r['verdict'] for r in flat)
        reasons = Counter(x for r in flat for x in r['reasons'])
        clear = [r['min_clearance_m'] for r in flat if r.get('min_clearance_m') is not None]
        picks = {'A': [], 'B': [], 'C': [], 'D': []}
        for s in scenes:
            rows = s['rows']
            picks['A'].append(0)
            picks['B'].append(next((i for i, r in enumerate(rows) if r['old_near'] is False), None))
            picks['C'].append(next((i for i, r in enumerate(rows) if r['verdict'] == 'VALID'), None))
            picks['D'].append(None if s['goal'] is None else P.select(rows, [r['goal'] for r in rows]))
            s['picks'] = {k: picks[k][-1] for k in picks}
        methods = {}
        for key, chosen in picks.items():
            sel = [(s, s['rows'][i]) for s, i in zip(scenes, chosen) if i is not None]
            withgoal = [r for _, r in sel if r['goal']]
            if key == 'A':
                accepted = len(flat)
            elif key == 'B':
                accepted = sum(r['old_near'] is False for r in flat)
            elif key == 'C':
                accepted = v['VALID']
            else:
                accepted = sum(s['goal'] is not None and P.score(r, r['goal']) is not None for s in scenes for r in s['rows'])
            ok_scene = sum(i is not None for i in chosen)
            methods[key] = {
                'candidates': len(flat), 'accepted': accepted, 'rejected_or_unevaluable': len(flat) - accepted,
                'scenes': len(scenes), 'scenes_with_selection': ok_scene, 'scenes_without_selection': len(scenes) - ok_scene,
                'selected_goal_aligned': f"{sum(r['goal']['aligned'] for r in withgoal)}/{len(withgoal)}",
                'selected_verdicts_by_evaluator': Counter(r['verdict'] for _, r in sel),
                'selected_old_near': sum(bool(r['old_near']) for _, r in sel)}
        ctrl = {k: Counter(s['ctrl'][k]['verdict'] for s in scenes if k in s['ctrl']) for k in ('driven', 'nav2_plan')}
        ctrl_reasons = {k: Counter(x for s in scenes if k in s['ctrl'] for x in s['ctrl'][k]['reasons']) for k in ('driven', 'nav2_plan')}
        out[name] = {
            'verdicts': v, 'reasons_nonexclusive': reasons,
            'min_clearance_m': {'n': len(clear), 'min': pct(clear, 0), 'p10': pct(clear, 10), 'median': pct(clear, 50)},
            'scenes_with_valid': sum(any(r['verdict'] == 'VALID' for r in s['rows']) for s in scenes),
            'scenes_all_rejected': sum(all(r['verdict'].startswith('REJECT') for r in s['rows']) for s in scenes),
            'scenes_goal_available': sum(s['goal'] is not None for s in scenes),
            'raw_goal_aligned_all': f"{sum(r['goal']['aligned'] for r in flat if r['goal'])}/{sum(bool(r['goal']) for r in flat)}",
            'old_near_candidates': sum(bool(r['old_near']) for r in flat),
            'old_pass_but_swept_collision': sum(r['old_near'] is False and any(x.startswith('collision') for x in r['reasons']) for r in flat),
            'old_reject_but_no_swept_collision': sum(bool(r['old_near']) and not any(x.startswith('collision') for x in r['reasons']) for r in flat),
            'valid_with_static_map_conflict': sum(r['verdict'] == 'VALID' and bool(r.get('static_map_conflict')) for r in flat),
            'eval_ms': {'median': pct([r['eval_ms'] for r in flat], 50), 'p95': pct([r['eval_ms'] for r in flat], 95),
                        'max': pct([r['eval_ms'] for r in flat], 100)},
            'methods': methods, 'controls': ctrl, 'control_reasons': ctrl_reasons}
        if name == 'main':
            detail = scenes
    with open(K.HERE / 'runs/summary_219.json', 'x') as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    with open(K.HERE / 'runs/rows_219.json', 'x') as f:
        json.dump(detail, f)
    print(json.dumps(out['main'], ensure_ascii=False, indent=1))
    for k in out:
        if k != 'main':
            print(k, dict(out[k]['verdicts']), 'scenes_valid', out[k]['scenes_with_valid'], 'ctrl', {a: dict(b) for a, b in out[k]['controls'].items()})


main()
