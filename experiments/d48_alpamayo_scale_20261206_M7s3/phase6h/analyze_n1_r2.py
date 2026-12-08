"""[d48/6h] N1 분석(CPU, 추론 없음). PLAN_N1.md §4·§5 의 조건과 판정 기준을 그대로 적용한다.

원리
  - 같은 조건(arm)·같은 행(또는 장면·명령)·같은 sample seed 의 출력끼리만 비교한다. 조건이 다른 수치는 따로 둔다.
  - 정답 있는 집합: reeval7.metrics, L-B0 의 95 % 구간은 episode 를 다시 뽑는 bootstrap.
  - 정지 명령: 장면 안의 9개 출력(명령 3 × seed 3)의 정지 비율 차를 장면 12개를 다시 뽑아 구간을 낸다.
  - 장면 지표는 d47 analyze_adapters 를 별도 process 로 부른다(import 하면 실행되는 원본이라 고치지 않는다).
사용: /usr/bin/python3 -s -B analyze_n1.py <새 출력 폴더>
"""
import ast
import json
import math
import subprocess
import sys
import types
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
D47 = HERE.parents[1] / 'd47_path_eval_20261206_E5q2'
D45X = HERE.parents[1] / 'd45_alpamayo_train_20261205_T3k1'
sys.path.insert(0, str(D47))
sys.path.insert(0, str(HERE.parent / 'phase6f'))
import common as K                    # noqa: E402
from analyze_nl import stopped        # noqa: E402
from rows import Scene                # noqa: E402


def load_without_main(path):
    tree = ast.parse(path.read_text())
    assert ast.unparse(tree.body[-1]).startswith('main(')
    tree.body.pop()
    space = {'__name__': path.stem, '__file__': str(path)}
    exec(compile(tree, str(path), 'exec'), space)
    return types.SimpleNamespace(**space)


R = load_without_main(HERE.parent / 'phase6f/reeval7.py')
MODELS = ('B0', 'L43', 'L44', 'L45')
GT = ('val_manual', 'val_uvc')


def direction_of(w):
    yaw = math.degrees(w[-1][2])
    return 'left' if yaw > 30 else 'right' if yaw < -30 else 'straight' if w[-1][0] > 0.5 else 'stop_or_other'


def want_of(goal):
    return 'left' if 'left' in goal else 'right' if 'right' in goal else 'straight'


def read(path):
    return [json.loads(x) for x in open(path, encoding='utf-8')]


def main(out):
    out = Path(out)
    out.mkdir()
    P = defaultdict(dict)                      # (arm, set, model) -> (id, seed) -> record(waypoints, goal)
    labels = {}
    for r in read(D45X / 'runs/limo_1205_v2/eval.jsonl'):
        if r.get('kind') == 'predict' and r['set'] in GT:
            P[('A0', r['set'], {'B0': 'B0', 'L': 'L43'}[r['model']])][(r['id'], r['seed'])] = r
            labels[(r['set'], r['id'])] = r['label']
    for r in read(D47 / 'runs/adapter_eval.jsonl'):
        if r.get('model') in ('B0', 'L@1000x1.0'):
            P[({'nl': 'F25', 'm0a': 'M0'}[r['set']], r['set'], 'B0' if r['model'] == 'B0' else 'L43')][(r['id'], r['seed'])] = r
    for r in read(HERE.parent / 'phase6g/runs/infer_hist.jsonl'):
        if r.get('kind') == 'predict' and r['arm'] == 'B15':
            P[('B15', r['set'], {'B0': 'B0', 'L': 'L43'}[r['model']])][(r['base'], r['seed'])] = r
    new = read(HERE / 'runs/infer_n1_r2.jsonl')
    end = new[-1]
    assert end['kind'] == 'end', '추론이 끝나지 않음'
    for r in new:
        if r['kind'] == 'predict':
            P[(r['arm'], r['set'], r['model'])][(r['id'], r['seed'])] = r
    for (arm, s, m), v in P.items():
        assert set(v) == set(P[(arm, s, 'B0')]), (arm, s, m, len(v), len(P[(arm, s, 'B0')]))
    res = {'gate': next(r for r in new if r['kind'] == 'gate'), 'nonfinite_new': sum(not r['finite'] for r in new if r['kind'] == 'predict')}

    # ---------------- 정답 있는 집합
    audit = {(r['set'], f"{r['episode_id']}_r{r['row']}"): r for r in read(HERE.parent / 'phase6f/runs/audit7b/rows.jsonl')}
    rec = K.Record()
    scenes = {}
    res['gt'] = {}
    for arm in ('A0', 'B15'):
        for split in GT:
            ids = sorted({i for i, _ in P[(arm, split, 'B0')]})
            entry = {'rows': len(ids), 'episodes': len({i.rsplit('_r', 1)[0] for i in ids}), 'models': {}, 'L_minus_B0': {}}
            per = {}
            for m in MODELS:
                rows, verdicts, cm = {}, Counter(), []
                for i in ids:
                    recs = [P[(arm, split, m)][(i, s)] for s in (0, 1, 2)]
                    ms = [R.metrics(r['waypoints'], labels[(split, i)]) for r in recs]
                    goal = P[('A0', split, 'B0')][(i, 0)]['goal']
                    hit = [direction_of(r['waypoints']) == want_of(goal) for r in recs]
                    rows[i] = {**{k: R.mean([x[k] for x in ms]) for k in ms[0]}, 'hit': hit,
                               'spread': max(math.dist(a['waypoints'][-1][:2], b['waypoints'][-1][:2]) for a in recs for b in recs)}
                    cm += hit
                    if split == 'val_uvc':
                        if i not in scenes:
                            scenes[i] = Scene(rec, audit[('limo_val_uvc', i)]['t_start'])
                        verdicts.update(scenes[i].row(r['waypoints'])['verdict'] for r in recs)
                per[m] = rows
                entry['models'][m] = {**{k: R.mean([r[k] for r in rows.values()]) for k in ('ade', 'fde', 'end_yaw', 'seg_dir', 'length_signed', 'spread')},
                                      'command_match': [sum(cm), len(cm)], **({'evaluator': dict(verdicts)} if verdicts else {})}
            for m in MODELS[1:]:
                d = {}
                for k in ('ade', 'fde', 'end_yaw', 'seg_dir'):
                    g = defaultdict(list)
                    for i in ids:
                        a, b = per[m][i][k], per['B0'][i][k]
                        if a is not None and b is not None:
                            g[i.rsplit('_r', 1)[0]].append(a - b)
                    d[k] = R.bootstrap(g)
                entry['L_minus_B0'][m] = d
            res['gt'][f'{arm}|{split}'] = entry

    # ---------------- 장면(F25·B15)과 M0
    flat = out / 'scene_flat.jsonl'
    with open(flat, 'x') as f:
        for (arm, s, m), v in P.items():
            if s in ('nl', 'm0a'):
                for (i, seed), r in v.items():
                    f.write(json.dumps({'model': f'{m}|{arm}', 'set': s, 'id': i, 'goal': r['goal'], 'seed': seed, 'finite': r['finite'],
                                        'waypoints': r['waypoints']}) + '\n')
    subprocess.run([sys.executable, '-s', '-B', 'analyze_adapters.py', str(flat), str(out / 'scene_summary.json')], cwd=D47, check=True)
    jobs = {j['id']: j for j in json.loads((K.BIG / 'jobs_nl.json').read_text())['jobs']}
    res['stop'] = {}
    for arm in ('F25', 'B15'):
        per = {}
        for m in MODELS:
            g = defaultdict(list)
            for (i, seed), r in P[(arm, 'nl', m)].items():
                if jobs[i]['meta']['cmd'] in (7, 8, 9):
                    g[jobs[i]['meta']['scene']].append(float(stopped(r['waypoints'])))
            per[m] = g
        block = {}
        for m in MODELS:
            e = {'stop': [int(sum(map(sum, per[m].values()))), sum(map(len, per[m].values()))],
                 'by_scene': [int(sum(per[m][s])) for s in sorted(per[m])]}
            if m != 'B0':
                e['L_minus_B0_fraction'] = R.bootstrap({s: [a - b for a, b in zip([np.mean(per[m][s])], [np.mean(per['B0'][s])])] for s in per[m]})
            block[m] = e
        res['stop'][arm] = block
    res['latency_sample_s_new'] = {m: [round(float(np.percentile(v, q)), 4) for q in (50, 95, 100)] for m in ('L44', 'L45')
                                   for v in [[r['sample_s'] for r in new if r['kind'] == 'predict' and r['model'] == m]]}
    res['eval_resources'] = {'peak_alloc_gib': end['peak_alloc_gib'], 'peak_reserved_gib': end['peak_reserved_gib'], 'wall_s': end['wall_s'],
                             'gpu_temp_max_c': max(r['gpu_temp_c'] for r in new if r['kind'] in ('resource',)),
                             'ram_available_min_gib': min(r['mem_available_gib'] for r in new if r['kind'] == 'resource')}

    # ---------------- 학습 기록
    res['train'] = {}
    for m, path in (('L43', D45X / 'runs/limo_1205_v2/train/log.jsonl'), ('L44', HERE / 'runs/seed44/log.jsonl'), ('L45', HERE / 'runs/seed45/log.jsonl')):
        log = read(path)
        tr = [r for r in log if r['kind'] == 'train']
        ev = {r['step']: r for r in log if r['kind'] == 'eval'}
        snaps = [r['resources'] for r in log if 'resources' in r]
        ends = [r for r in log if r['kind'] == 'end']
        res['train'][m] = {'val_loss': {s: round(r['val_loss'], 4) for s, r in sorted(ev.items())},
                           'train_probe_loss_1000': round(ev[1000]['train_probe_loss'], 4),
                           'train_loss_last100_mean': round(float(np.mean([r['loss'] for r in tr[-100:]])), 4),
                           'starts': sum(r['kind'] == 'start' for r in log), 'ends': [r['reason'][:30] for r in ends],
                           'frozen_unchanged': all(r['frozen_unchanged'] for r in ends), 'wall_s': round(sum(r['wall_s'] for r in ends), 1),
                           'peak_alloc_gib': max(r['peak_alloc_gib'] for r in tr), 'max_rss_gib': max(r['max_rss_gib'] for r in ends),
                           'gpu_temp_max_c_snapshots': max(s['gpu_temp_c'] for s in snaps), 'ram_available_min_gib': min(s['mem_available_gib'] for s in snaps),
                           'swapin_max_pages_s': max(s['swapin_pages_s'] for s in snaps)}
    with open(out / 'summary_n1.json', 'x') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps(res['stop']))
    for k, e in res['gt'].items():
        for m, v in e['models'].items():
            print(k, m, v)
        for m, d in e['L_minus_B0'].items():
            print(k, m, '-B0', {n: (x['mean'], x['ci95']) for n, x in d.items()})
    for m, v in res['train'].items():
        print(m, {n: x for n, x in v.items() if n != 'val_loss'}, v['val_loss'][1000], min(v['val_loss'].values()))
    print(res['eval_resources'], res['latency_sample_s_new'])


main(sys.argv[1])
