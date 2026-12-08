"""[d50] d49(이론 바닥 기준) 대 d50(측정 바닥 기준) 합성 검출률 표. 거리 0.6·0.9 m, 비관 가정, 두 기록 합산 %."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
NAMES = ['fixed', 'fixed_imu', 'near_plane', 'line', 'cell_step', 'd20_r3']
KINDS = ['box2', 'box3', 'box5', 'sill24', 'stepup24', 'cable5', 'cable10', 'drop5', 'drop15']
old = json.loads((HERE.parent / 'd49_terrain_nav_20261206_T7n2/runs/eval_methods_r1.json').read_text())
new = json.loads((HERE / 'runs/d49_methods_anchored.json').read_text())


def rate(r, kind, name, dists=(0.6, 0.9), records=None):
    total = hit = 0
    for rn, rec in r['recordings'].items():
        if records and rn not in records:
            continue
        for d in dists:
            s = rec['injected'].get(f'{kind}@{d}/pessimistic/{name}')
            if s:
                total, hit = total + s[0], hit + s[1]
    return None if not total else round(100 * hit / total)


print('| 대상 |', ' | '.join(NAMES), '|')
print('|---|' + '---|' * len(NAMES))
for k in KINDS:
    print(f'| {k} |', ' | '.join(f'{rate(old, k, n)} → {rate(new, k, n)}' for n in NAMES), '|')
print('1.2 m box5:', {n: (rate(old, 'box5', n, (1.2,)), rate(new, 'box5', n, (1.2,))) for n in NAMES})
for k in ('cable5', 'cable10'):
    print(k, 'optimistic max', max(round(100 * s[1] / s[0]) for rec in new['recordings'].values() for key, s in rec['injected'].items() if key.startswith(k + '@') and '/optimistic/' in key and s[0]))
