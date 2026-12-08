"""[d45] 결과 해석용 대조 분석(CPU).
1) 보폭 대조: 원본(B0) 경로의 x,y에 상수 k를 곱한 것만으로 위치 오차가 얼마나 줄어드는가. k는 val에서 고르고 test에 적용.
2) LIMO 명령별 방향 일치와 'Stop' 명령 반응.
사용: python controls.py eval_main.jsonl out.json"""
import json, math, sys
from collections import defaultdict
rows = [r for r in map(json.loads, open(sys.argv[1])) if r['kind'] == 'predict']
def ade(r, k=1.0):
    return sum(math.dist((p[0] * k, p[1] * k), q[:2]) for p, q in zip(r['waypoints'], r['label'])) / 8
def fde(r, k=1.0):
    return math.dist((r['waypoints'][-1][0] * k, r['waypoints'][-1][1] * k), r['label'][-1][:2])
def mean(v):
    return round(sum(v) / len(v), 4)
out = {'scale_control': {}}
for tune, apply in [('val', 'test'), ('val', 'val'), ('gz_val', 'gz_val')]:
    base_tune = [r for r in rows if r['model'] == 'B0' and r['set'] == tune]
    k = min((i / 100 for i in range(80, 301, 5)), key=lambda k: sum(ade(r, k) for r in base_tune))
    base = [r for r in rows if r['model'] == 'B0' and r['set'] == apply]
    entry = {'k_from': tune, 'k': k, 'B0_ade': mean([ade(r) for r in base]), 'B0_scaled_ade': mean([ade(r, k) for r in base]),
             'B0_scaled_fde': mean([fde(r, k) for r in base])}
    for m in ('P', 'S', 'PS'):
        s = [r for r in rows if r['model'] == m and r['set'] == apply]
        entry[f'{m}_ade'] = mean([ade(r) for r in s])
    out['scale_control'][f'{apply}(k:{tune})'] = entry
limo = defaultdict(lambda: defaultdict(list))
for r in rows:
    if r['set'].startswith('limo_single'):
        limo[r['id'] + ' | ' + r['goal']][r['model']].append((r['direction'], r['flags'], round(r['metrics']['length_m'], 2)))
out['limo_single'] = {g: {m: {'directions': dict((d, sum(x[0] == d for x in v)) for d in {x[0] for x in v}), 'near_lidar': sum('NEAR_LIDAR' in x[1] for x in v),
                                'stop_flag': sum('STOP' in x[1] for x in v), 'n': len(v), 'len_mean': mean([x[2] for x in v])} for m, v in ms.items()} for g, ms in limo.items()}
json.dump(out, open(sys.argv[2], 'x'), ensure_ascii=False, indent=1)
print(json.dumps(out['scale_control'], indent=1))
for g, ms in out['limo_single'].items():
    print(g); 
    for m, v in ms.items(): print('   ', m, v['directions'], 'near', v['near_lidar'], 'stop', v['stop_flag'], '/', v['n'], 'len', v['len_mean'])
