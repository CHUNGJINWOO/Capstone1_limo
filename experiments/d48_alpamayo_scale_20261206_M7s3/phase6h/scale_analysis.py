"""[d48/6h] L adapter 적용 배율 분석(CPU, 기존 d47 출력 재사용, 추론·학습 없음).

배율은 lora_B 에 곱한 값이다(LoRA 출력 = 배율 × B·A·x). 배율 0 은 B0 와 같은 식이다.
장면 지표는 17:32 녹화 12장면(개발·진단 자료)이며 정답 경로가 없어 위치·방향 '오차'는 여기서 나오지 않는다.
사용: /usr/bin/python3 -s -B scale_analysis.py <새 출력.json>
"""
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
D47 = HERE.parents[1] / 'd47_path_eval_20261206_E5q2'
sys.path.insert(0, str(D47))
import common as K                    # noqa: E402
from analyze_nl import stopped        # noqa: E402


def main(out):
    jobs = {j['id']: j for j in json.loads((K.BIG / 'jobs_nl.json').read_text())['jobs']}
    names = ['L@1000x0.0', 'L@1000x0.1', 'L@1000x0.25', 'L@1000x0.5', 'L@1000x0.75', 'L@1000x1.0']
    stop = {n: defaultdict(list) for n in names}
    out_nl = {n: {} for n in names}
    for line in open(D47 / 'runs/adapter_eval.jsonl'):
        r = json.loads(line)
        if r.get('set') == 'nl' and r['model'] in stop:
            m = jobs[r['id']]['meta']
            out_nl[r['model']][(r['id'], r['seed'])] = r['waypoints']
            if m['cmd'] in (7, 8, 9):
                stop[r['model']][m['scene']].append(float(stopped(r['waypoints'])))
    summary = json.loads((D47 / 'runs/summary_adapters.json').read_text())
    rng = np.random.default_rng(0)
    idx = rng.integers(0, 12, (5000, 12))
    res = {}
    base = np.array([np.mean(stop[names[0]][s]) for s in sorted(stop[names[0]])])
    for n in names:
        v = np.array([np.mean(stop[n][s]) for s in sorted(stop[n])])
        d = v - base
        shift = [math.dist(out_nl[n][k][-1][:2], out_nl[names[0]][k][-1][:2]) for k in out_nl[n]]
        s = summary[n]
        res[n] = {'stop_c7_9': s['stop_c7_9'], 'stop_fraction_minus_scale0_ci95': [round(float(d.mean()), 3)] + np.quantile(d[idx].mean(1), [.025, .975]).round(3).tolist(),
                  'scenes_up_down': [int((d > 0).sum()), int((d < 0).sum())], 'm0_total_144': s['m0a_total'], 'dir_all_288': s['dir_all'],
                  'dir_dest_108': s['dir_dest_c2_4'], 'dir_general_36': s['dir_general_c0'], 'collision_144': s['eval_c0_c2_4']['REJECT_COLLISION'],
                  'valid_144': s['eval_c0_c2_4']['VALID'], 'unobserved_144': s['eval_c0_c2_4']['REJECT_UNOBSERVED'],
                  'dest_shift_deg': s['dest_shift_toward_deg_median'], 'moved_general_m': s['moved_c0_median_m'],
                  'end_shift_from_scale0_m_median': round(float(np.median(shift)), 3)}
    with open(out, 'x') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    for n, v in res.items():
        print(n, v)


main(sys.argv[1])
