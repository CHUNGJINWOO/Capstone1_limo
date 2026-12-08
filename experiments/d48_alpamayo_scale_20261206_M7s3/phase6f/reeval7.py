"""[d48] Phase 7C: 기존 d45 L 평가 출력(B0·L, seed 3개)을 새 지표 체계로 다시 집계한다(추론 없음, CPU).

지표 (좌표: 현재 프레임 몸체 [전방 x, 왼쪽 y, yaw], 8점은 '이동 단계'이며 시간이 아니다)
  ADE/FDE         단계별 위치 오차 평균/마지막 점
  end_yaw         마지막 yaw 오차(최단 각)
  seg_dir         단계 벡터의 방위 오차. 정답 단계가 0.05 m 이상인 곳만. 예측이 그 단계에서 안 움직이면(0.02 m 미만) 따로 센다
  length          경로 길이 오차(부호 있음: 예측-정답)
  paired          같은 행의 seed 평균끼리 L-B0. 신뢰구간은 행이 아니라 episode 를 다시 뽑는 bootstrap(이웃 행은 독립이 아니다)
  drivability     val_uvc(17:32 녹화)만: d47 평가기(차체 + 3 cm, LiDAR·Depth 로 비었음 확인). 관측이 없는 곳은 안전이 아니라 거부다.
                  정답 경로(실제로 지나간 길)도 같은 평가기에 넣어 평가기의 보수성을 같이 보인다.
사용: /usr/bin/python3 -s -B reeval7.py <새 출력.json>
"""
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'd47_path_eval_20261206_E5q2'))
import common as K            # noqa: E402
from rows import Scene        # noqa: E402

EVAL = HERE.parents[1] / 'd45_alpamayo_train_20261205_T3k1/runs/limo_1205_v2/eval.jsonl'


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def metrics(w, g):
    w, g = np.array(w, float), np.array(g, float).reshape(8, 3)
    pw, pg = np.vstack([[0, 0], w[:, :2]]), np.vstack([[0, 0], g[:, :2]])
    dw, dg = np.diff(pw, axis=0), np.diff(pg, axis=0)
    lw, lg = np.hypot(*dw.T), np.hypot(*dg.T)
    err = np.hypot(*(w[:, :2] - g[:, :2]).T)
    judged = lg >= 0.05
    frozen = judged & (lw < 0.02)
    ang = [abs(math.degrees(wrap(math.atan2(*dw[i][::-1]) - math.atan2(*dg[i][::-1])))) for i in range(8) if judged[i] and not frozen[i]]
    return {'ade': float(err.mean()), 'fde': float(err[-1]), 'end_yaw': abs(math.degrees(wrap(w[-1, 2] - g[-1, 2]))),
            'seg_dir': float(np.mean(ang)) if ang else None, 'frozen_steps': int(frozen.sum()), 'judged_steps': int(judged.sum()),
            'length_signed': float(lw.sum() - lg.sum()), 'length_abs': float(abs(lw.sum() - lg.sum())),
            'max_step_turn_deg': max(abs(math.degrees(wrap(a - b))) for a, b in zip(w[:, 2], np.concatenate([[0], w[:-1, 2]])))}


def mean(v):
    v = [x for x in v if x is not None]
    return round(float(np.mean(v)), 4) if v else None


def bootstrap(groups, n=5000):
    """groups: episode -> 차이 목록."""
    keys = list(groups)
    rng = np.random.default_rng(0)
    s = np.array([sum(groups[k]) for k in keys])
    c = np.array([len(groups[k]) for k in keys])
    idx = rng.integers(0, len(keys), (n, len(keys)))
    means = s[idx].sum(1) / c[idx].sum(1)
    return {'mean': round(float(s.sum() / c.sum()), 4), 'ci95': np.quantile(means, [.025, .975]).round(4).tolist(), 'episodes': len(keys), 'rows': int(c.sum())}


def main(out):
    audit = {(r['set'], f"{r['episode_id']}_r{r['row']}"): r for r in map(json.loads, open(HERE / 'runs/audit7b/rows.jsonl', encoding='utf-8'))}
    preds, labels, latency, direction = defaultdict(dict), {}, defaultdict(list), defaultdict(dict)
    for line in open(EVAL):
        r = json.loads(line)
        if r.get('kind') != 'predict' or r['set'] not in ('val_manual', 'val_uvc'):
            continue
        preds[(r['model'], r['set'], r['id'])][r['seed']] = r['waypoints']
        direction[(r['model'], r['set'], r['id'])][r['seed']] = (r['direction'], r['goal'])
        labels[(r['set'], r['id'])] = r['label']
        latency[r['model']].append(r['sample_s'])
    res = {'source': str(EVAL.relative_to(HERE.parents[2])), 'note': 'val_uvc=17:32 녹화(여러 번 본 진단 자료), val_manual=manual9 끝 4분(제한 검증)', 'sets': {}}
    per = {}
    for split in ('val_manual', 'val_uvc'):
        entry = {}
        ids = sorted(i for (s, i) in labels if s == split)
        for model in ('B0', 'L'):
            rows = {}
            for i in ids:
                ms = [metrics(w, labels[(split, i)]) for _, w in sorted(preds[(model, split, i)].items())]
                a = audit[('limo_' + split, i)]
                d = direction[(model, split, i)]
                goal = d[0][1]
                want = 'left' if 'left' in goal else 'right' if 'right' in goal else 'straight'
                ends = [w[-1][:2] for w in preds[(model, split, i)].values()]
                rows[i] = {**{k: mean([m[k] for m in ms]) for k in ms[0]},
                           'command_match': [x[0] == want for x in d.values()], 'contradiction': bool(a['supervision']['command_contradiction']),
                           'shape': a['supervision']['shape'], 'goal': goal, 'episode': i.rsplit('_r', 1)[0],
                           'seed_spread_end_m': max(math.dist(p, q) for p in ends for q in ends)}
            per[(model, split)] = rows
            def block(sel):
                v = [rows[i] for i in sel]
                if not v:
                    return None
                cm = [x for r in v for x in r['command_match']]
                return {'rows': len(v), **{k: mean([r[k] for r in v]) for k in ('ade', 'fde', 'end_yaw', 'seg_dir', 'length_signed', 'length_abs', 'frozen_steps', 'max_step_turn_deg', 'seed_spread_end_m')},
                        'command_match': f'{sum(cm)}/{len(cm)}'}
            entry[model] = {'all': block(ids), 'without_command_contradiction': block([i for i in ids if not rows[i]['contradiction']]),
                            'by_command': {g: block([i for i in ids if rows[i]['goal'] == g]) for g in sorted({r['goal'] for r in rows.values()})},
                            'by_shape': {g: block([i for i in ids if rows[i]['shape'] == g]) for g in sorted({r['shape'] for r in rows.values()})}}
        paired = {}
        for key in ('ade', 'fde', 'end_yaw', 'seg_dir', 'length_abs'):
            g, better, worse = defaultdict(list), 0, 0
            for i in ids:
                a, b = per[('L', split)][i][key], per[('B0', split)][i][key]
                if a is None or b is None:
                    continue
                g[per[('L', split)][i]['episode']].append(a - b)
                better += a < b - 1e-9
                worse += a > b + 1e-9
            paired[key] = {**bootstrap(g), 'rows_L_better': better, 'rows_L_worse': worse}
        entry['paired_L_minus_B0'] = paired
        res['sets'][split] = entry
    res['latency_sample_s'] = {m: {'n': len(v), **{f'p{p}': round(float(np.percentile(v, p)), 4) for p in (50, 95, 99)}, 'max': round(max(v), 4)} for m, v in latency.items()}

    rec = K.Record()
    drive = defaultdict(list)
    for (s, i), label in sorted(labels.items()):
        if s != 'val_uvc':
            continue
        scene = Scene(rec, audit[('limo_val_uvc', i)]['t_start'])
        drive['driven_label'].append(scene.row(np.array(label).reshape(8, 3).tolist()))
        for model in ('B0', 'L'):
            drive[model] += [scene.row(w) for _, w in sorted(preds[(model, s, i)].items())]
    res['drivability_val_uvc'] = {}
    for name, v in drive.items():
        clear = [r['min_clearance_m'] for r in v if r.get('min_clearance_m') is not None]
        res['drivability_val_uvc'][name] = {
            'n': len(v), 'verdict': dict(Counter(r['verdict'] for r in v)), 'reasons': dict(Counter(x for r in v for x in r['reasons'])),
            'static_map_conflict': sum(bool(r.get('static_map_conflict')) for r in v),
            'min_clearance_m_q0_10_50': np.quantile(clear, [0, .1, .5]).round(3).tolist() if clear else None,
            'eval_ms_q50_max': [float(np.median([r['eval_ms'] for r in v])), max(r['eval_ms'] for r in v)]}
    with open(out, 'x') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    for s, e in res['sets'].items():
        for m in ('B0', 'L'):
            print(s, m, e[m]['all'])
            print(s, m, 'noncontra', e[m]['without_command_contradiction'])
        print(s, 'paired', json.dumps(e['paired_L_minus_B0']))
    print(res['latency_sample_s'])
    for k, v in res['drivability_val_uvc'].items():
        print(k, v)


main(sys.argv[1])
