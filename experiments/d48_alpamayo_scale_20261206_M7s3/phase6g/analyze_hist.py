"""[d48/6g] 이력 간격 비교의 쌍별 분석(CPU, 추론 없음). PLAN_HIST.md §5.

원리
  - 같은 (행 또는 장면·명령, seed, 모델)에서 arm 만 다른 두 출력을 짝지어 차이를 낸다. 같은 초기 잡음을 쓰므로 차이는 이력 영상에서 온다.
  - GT 지표는 reeval7.metrics, 신뢰구간은 episode 를 다시 뽑는 bootstrap(이웃 행은 독립이 아니다).
  - 장면 지표는 d47 analyze_adapters 를 그대로 쓴다(arm 을 model 이름에 붙여 넘긴다). 정답이 없어 경로 오차는 내지 않는다.
  - 비교 크기: 같은 입력에서 seed 만 바꿨을 때의 끝점 퍼짐.
좌표: [전방 m, 왼쪽 m, yaw rad], 8점은 이동 단계(시간 아님).
사용: /usr/bin/python3 -s -B analyze_hist.py <새 출력 폴더>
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
sys.path.insert(0, str(HERE.parents[1] / 'd47_path_eval_20261206_E5q2'))
sys.path.insert(0, str(HERE.parent / 'phase6f'))
import common as K                # noqa: E402
from analyze_nl import moved, stopped      # noqa: E402
from rows import Scene            # noqa: E402

BIG = ROOT / 'local_data/d48_alpamayo_scale_M7s3/phase6g'


def load_without_main(path):
    """phase6f/reeval7.py 는 import 하면 마지막 줄의 main() 이 실행된다. 원본을 고치지 않고 그 호출만 빼고 불러온다."""
    tree = ast.parse(path.read_text())
    assert ast.unparse(tree.body[-1]).startswith('main(')
    tree.body.pop()
    space = {'__name__': path.stem, '__file__': str(path)}
    exec(compile(tree, str(path), 'exec'), space)
    return types.SimpleNamespace(**space)


R = load_without_main(HERE.parent / 'phase6f/reeval7.py')
MODELS = ('B0', 'L')
GT = ('val_uvc', 'val_manual')


def direction_of(w):
    """d45lib.direction_of 와 같은 식(torch 없이)."""
    yaw = math.degrees(w[-1][2])
    return 'left' if yaw > 30 else 'right' if yaw < -30 else 'straight' if w[-1][0] > 0.5 else 'stop_or_other'


def want_of(goal):
    return 'left' if 'left' in goal else 'right' if 'right' in goal else 'straight'


def pct(v, qs=(50, 95)):
    return {**{f'p{p}': round(float(np.percentile(v, p)), 4) for p in qs}, 'max': round(float(max(v)), 4), 'n': len(v)}


def history_summary(jobs):
    out = {}
    for key in sorted({(j['set'], j['arm']) for j in jobs}):
        g = [j for j in jobs if (j['set'], j['arm']) == key]
        if key[0] == 'nl':                                    # 장면마다 명령만 다르므로 장면당 1번
            g = list({j['meta']['scene']: j for j in g}.values())
        tr = [h for j in g for h in j['meta']['history']]
        span = [sum(h['d_m'] for h in j['meta']['history']) for j in g]
        secs = [sum(h['dt_s'] for h in j['meta']['history']) for j in g]
        out['|'.join(key)] = {'inputs': len(g), 'images_q': np.quantile([len(j['frames']) for j in g], [0, .5, 1]).tolist(),
                              'step_m_median': round(float(np.median([h['d_m'] for h in tr])), 3),
                              'turn_only_transition_share(d<0.05,|yaw|>=10)': round(float(np.mean([h['d_m'] < .05 and abs(h['dyaw_deg']) >= 10 for h in tr])), 3),
                              'transition_dt_s_median_p90_max': [round(float(x), 2) for x in np.quantile([h['dt_s'] for h in tr], [.5, .9, 1])],
                              'span_m_median': round(float(np.median(span)), 2), 'span_s_median': round(float(np.median(secs)), 1),
                              'inputs_with_repeated_image': sum(len(set(j['frames'])) < len(j['frames']) for j in g)}
    return out


def main(out):
    out = Path(out)
    out.mkdir()
    jobs = json.loads((BIG / 'jobs_hist.json').read_text())['jobs']
    job_of = {j['id']: j for j in jobs}
    records = [json.loads(x) for x in open(HERE / 'runs/infer_hist.jsonl', encoding='utf-8')]
    preds = [r for r in records if r['kind'] == 'predict']
    end = records[-1]
    assert end['kind'] == 'end', '추론이 끝나지 않음'
    P = defaultdict(dict)                                     # (set, arm, model) -> (base, seed) -> waypoints
    for r in preds:
        P[(r['set'], r['arm'], r['model'])][(r['base'], r['seed'])] = r['waypoints']
    labels = {}
    for line in open(R.EVAL):
        r = json.loads(line)
        if r.get('kind') == 'predict' and r['set'] in GT:
            labels[(r['set'], r['id'])] = r['label']

    result = {'gates': {'checked': end['checked'], 'worst_abs_diff': end['worst_abs_diff']},
              'nonfinite': sum(not r['finite'] for r in preds), 'history': history_summary(jobs),
              'resources': {'peak_alloc_gib': end['peak_alloc_gib'], 'peak_reserved_gib': end['peak_reserved_gib'], 'wall_s': end['wall_s'],
                            'sample_s': {m: pct([r['sample_s'] for r in preds if r['model'] == m]) for m in MODELS},
                            'encode_s_by_images': {}}}
    enc = defaultdict(list)
    for r in preds:
        if r['model'] == 'B0' and r['seed'] == 0:
            enc[len(job_of[r['id']]['frames'])].append(r['encode_s'])
    result['resources']['encode_s_by_images'] = {n: pct(v) for n, v in sorted(enc.items())}

    # ---------------- 정답 있는 집합
    rec = K.Record()
    scenes = {}
    result['gt'] = {}
    for split in GT:
        ids = sorted({b for b, _ in P[(split, 'A0', 'B0')]})
        entry = {'rows': len(ids), 'episodes': len({i.rsplit('_r', 1)[0] for i in ids}), 'arms': {}, 'paired': {}}
        per = {}
        for model in MODELS:
            for arm in ('A0', 'B15', 'B25'):
                rows = {}
                verdicts, reasons = Counter(), Counter()
                for i in ids:
                    ws = [P[(split, arm, model)][(i, s)] for s in (0, 1, 2)]
                    ms = [R.metrics(w, labels[(split, i)]) for w in ws]
                    goal = job_of[f'{split}|{i}|{arm}']['goal']
                    rows[i] = {**{k: R.mean([m[k] for m in ms]) for k in ms[0]},
                               'command_match': [direction_of(w) == want_of(goal) for w in ws],
                               'seed_spread_end_m': max(math.dist(a[-1][:2], b[-1][:2]) for a in ws for b in ws)}
                    if split == 'val_uvc':
                        if i not in scenes:
                            scenes[i] = Scene(rec, job_of[f'{split}|{i}|A0']['meta']['t_current'])
                        for w in ws:
                            e = scenes[i].row(w)
                            verdicts[e['verdict']] += 1
                            reasons.update(e['reasons'])
                per[(model, arm)] = rows
                cm = [x for r in rows.values() for x in r['command_match']]
                block = {k: R.mean([r[k] for r in rows.values()]) for k in ('ade', 'fde', 'end_yaw', 'seg_dir', 'length_signed', 'length_abs', 'frozen_steps', 'seed_spread_end_m')}
                block['command_match'] = f'{sum(cm)}/{len(cm)}'
                if verdicts:
                    block['evaluator'] = dict(verdicts)
                    block['reasons'] = dict(reasons)
                entry['arms'][f'{model}|{arm}'] = block

        def paired(a, b):
            """a - b (key 는 (model, arm))."""
            res = {}
            for key in ('ade', 'fde', 'end_yaw', 'seg_dir', 'length_abs', 'length_signed'):
                g = defaultdict(list)
                better = worse = 0
                for i in ids:
                    x, y = per[a][i][key], per[b][i][key]
                    if x is None or y is None:
                        continue
                    g[i.rsplit('_r', 1)[0]].append(x - y)
                    better += x < y - 1e-9
                    worse += x > y + 1e-9
                res[key] = {**R.bootstrap(g), 'rows_lower': better, 'rows_higher': worse}
            gained = sum(x and not y for i in ids for x, y in zip(per[a][i]['command_match'], per[b][i]['command_match']))
            lost = sum(y and not x for i in ids for x, y in zip(per[a][i]['command_match'], per[b][i]['command_match']))
            res['command_match_gained_lost'] = [gained, lost]
            d = [math.dist(P[(split, a[1], a[0])][(i, s)][-1][:2], P[(split, b[1], b[0])][(i, s)][-1][:2]) for i in ids for s in (0, 1, 2)]
            res['end_point_shift_m_median_p90'] = [round(float(np.quantile(d, q)), 3) for q in (.5, .9)]
            return res

        for model in MODELS:
            entry['paired'][f'{model}: B25-B15'] = paired((model, 'B25'), (model, 'B15'))
            entry['paired'][f'{model}: B15-A0'] = paired((model, 'B15'), (model, 'A0'))
        for arm in ('A0', 'B15', 'B25'):
            entry['paired'][f'L-B0 @{arm}'] = paired(('L', arm), ('B0', arm))
        # A0 의 이력이 이미 같은 영상이면(역방향 0.15 = 원래 선택) 그 사실을 센다
        entry['inputs_B15_identical_to_A0'] = sum(job_of[f'{split}|{i}|B15']['frames'] == job_of[f'{split}|{i}|A0']['frames'] for i in ids)
        entry['inputs_B25_identical_to_B15'] = sum(job_of[f'{split}|{i}|B25']['frames'] == job_of[f'{split}|{i}|B15']['frames'] for i in ids)
        result['gt'][split] = entry

    # ---------------- 장면 집합
    flat = out / 'nl_by_arm.jsonl'
    with open(flat, 'x') as f:
        for r in preds:
            if r['set'] == 'nl':
                f.write(json.dumps({'model': f"{r['model']}|{r['arm']}", 'set': 'nl', 'id': r['base'], 'goal': r['goal'], 'seed': r['seed'],
                                    'finite': r['finite'], 'waypoints': r['waypoints']}) + '\n')
    # analyze_adapters 는 import 하면 바로 실행되므로 d47 원본을 고치지 않고 별도 process 로 부른다
    subprocess.run([sys.executable, '-s', '-B', 'analyze_adapters.py', str(flat), str(out / 'nl_summary.json')],
                   cwd=HERE.parents[1] / 'd47_path_eval_20261206_E5q2', check=True)
    nl_jobs = {j['id']: j for j in json.loads((K.BIG / 'jobs_nl.json').read_text())['jobs']}
    ev = {}

    def evaluate(base, w):
        m = nl_jobs[base]['meta']
        if m['scene'] not in ev:
            ev[m['scene']] = Scene(rec, m['t_obs']['wall_epoch'])
        return ev[m['scene']].row(w)

    pairs = {}
    for model in MODELS:
        for a, b in (('B15', 'B25'), ('B25', 'F25'), ('B15', 'F25'), ('W15', 'F25')):
            x, y = P[('nl', a, model)], P[('nl', b, model)]
            assert set(x) == set(y)
            shift, flips, stop_g, stop_l, length = [], Counter(), 0, 0, []
            for key in x:
                shift.append(math.dist(x[key][-1][:2], y[key][-1][:2]))
                length.append(moved(x[key]) - moved(y[key]))
                va, vb = evaluate(key[0], x[key])['verdict'], evaluate(key[0], y[key])['verdict']
                if va != vb:
                    flips[f'{b}:{vb} -> {a}:{va}'] += 1
                if nl_jobs[key[0]]['meta']['cmd'] in (7, 8, 9):
                    stop_g += stopped(x[key]) and not stopped(y[key])
                    stop_l += stopped(y[key]) and not stopped(x[key])
            pairs[f'{model}: {a} vs {b}'] = {'n': len(x), 'identical_outputs': sum(x[k] == y[k] for k in x),
                                             'end_shift_m_median_p90': [round(float(np.quantile(shift, q)), 3) for q in (.5, .9)],
                                             'moved_diff_m_median': round(float(np.median(length)), 3),
                                             f'stop_c7_9_only_in_{a}': stop_g, f'stop_c7_9_only_in_{b}': stop_l, 'verdict_changes': dict(flips)}
        spread = {}
        for arm in ('F25', 'B15', 'B25', 'W15'):
            g = P[('nl', arm, model)]
            spread[arm] = round(float(np.median([max(math.dist(g[(b, i)][-1][:2], g[(b, j)][-1][:2]) for i in (0, 1, 2) for j in (0, 1, 2))
                                                 for b in {k[0] for k in g}])), 3)
        pairs[f'{model}: seed_spread_end_median_m'] = spread
    result['nl_pairs'] = pairs
    with open(out / 'summary_hist.json', 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    print('gates', result['gates'], 'nonfinite', result['nonfinite'])
    for split, e in result['gt'].items():
        for k, v in e['arms'].items():
            print(split, k, {n: v[n] for n in ('ade', 'fde', 'end_yaw', 'seg_dir', 'command_match')}, v.get('evaluator', ''))


main(sys.argv[1])
