"""[d45] evaluate.py 결과 JSONL을 모델·묶음별 지표로 요약한다.  사용: python summarize.py EVAL.jsonl [...]"""
import json, math, sys
from collections import defaultdict

def direction_of(w):
    yaw = math.degrees(w[-1][2])
    return 'left' if yaw > 30 else 'right' if yaw < -30 else ('straight' if w[-1][0] > 0.5 else 'stop_or_other')

GOAL_DIR = [('turn left', 'left'), ('turn right', 'right'), ('go straight', 'straight')]
def expected(goal):
    g = goal.lower()
    for key, d in GOAL_DIR:
        if g.startswith(key):
            return d
    return None
def mean(v):
    return round(sum(v) / len(v), 4) if v else None
for path in sys.argv[1:]:
    groups, losses = defaultdict(list), defaultdict(list)
    for line in open(path):
        r = json.loads(line)
        if r['kind'] == 'predict':
            groups[(r['model'], r['set'])].append(r)
        elif r['kind'] == 'loss':
            losses[(r['model'], r['set'])].append(r['loss'])
    for key, rows in groups.items():
        out = {'n': len(rows), 'inputs': len({r['id'] for r in rows}), 'nonfinite': sum(not r['finite'] for r in rows), 'flow_loss': mean(losses.get(key, []))}
        lab = [r for r in rows if 'ade_m' in r['metrics']]
        if lab:
            out.update(ade_m=mean([r['metrics']['ade_m'] for r in lab]), fde_m=mean([r['metrics']['fde_m'] for r in lab]),
                       end_yaw_err_deg=mean([r['metrics']['yaw_err_end_deg'] for r in lab]),
                       label_dir_match=f"{sum(r['direction'] == direction_of(r['label']) for r in lab)}/{len(lab)}",
                       label_length_m=mean([sum(math.dist(a[:2], b[:2]) for a, b in zip([[0, 0]] + r['label'][:-1], r['label'])) for r in lab]))
        cmd = [r for r in rows if expected(r['goal'])]
        if cmd:
            out['command_match'] = f"{sum(r['direction'] == expected(r['goal']) for r in cmd)}/{len(cmd)}"
            for d in ('straight', 'left', 'right'):
                s = [r for r in cmd if expected(r['goal']) == d]
                if s:
                    out[f'match_{d}'] = f"{sum(r['direction'] == d for r in s)}/{len(s)}"
        by = defaultdict(list)
        for r in rows:
            by[r['id']].append(r['metrics']['end'])
        spread = []
        for ends in by.values():
            if len(ends) > 1:
                mx, my = sum(e[0] for e in ends) / len(ends), sum(e[1] for e in ends) / len(ends)
                spread.append(math.sqrt(sum((e[0] - mx) ** 2 + (e[1] - my) ** 2 for e in ends) / len(ends)))
        out.update(seed_spread_m=mean(spread), length_m=mean([r['metrics']['length_m'] for r in rows]), sample_s=mean([r['sample_s'] for r in rows]))
        flagged = [r for r in rows if 'flags' in r]
        if flagged:
            out['flags'] = {f: sum(f in r['flags'] for r in flagged) for f in ('STOP', 'BACKWARD', 'JUMP', 'NEAR_LIDAR')}
        print(path.rsplit('/', 1)[-1], key[0], key[1], json.dumps(out))
