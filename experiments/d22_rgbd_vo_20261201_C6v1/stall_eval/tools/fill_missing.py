#!/usr/bin/env python3
"""eval_real 에서 작업자 segfault 로 빠진 사례만 같은 사례 목록·같은 코드로 한 프로세스에서 다시 계산해 새 파일에 쓴다.
사용: tools/netns.sh <이름> <s> tools/fill_missing.py runs/<eval_real 폴더> <새 jsonl>"""
import json, pickle, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import eval_real as E
import harness as H

d = Path(sys.argv[1])
E.winit(str(d / 'cache.pkl'))
data = E._DATA
info = json.loads((d / 'info.json').read_text())
# eval_real.main 의 사례 생성과 같은 순서·난수
stills, assumed, moving = {}, {}, []
for name, x in data.items():
    if x['wheel'] and x['lid']:
        stills[name] = E.segments(x, 10.0, 'still')
        moving += [(name, a) for a in E.segments(x, 3.0, 'moving', limit=60)]
    elif x['lid']:
        assumed[name] = E.segments(x, 10.0, 'assumed')
allv = list(H.VARIANTS)
cases = []
for group, table in (('still', stills), ('assumed', assumed)):
    for name, segs in table.items():
        for a in segs:
            cases += [dict(test='T1a', group=group, bag=name, a=a, wheel=w, variants=allv) for w in ('spin', 'stalled')]
rng = np.random.default_rng(1201)
pool_s = [(name, a) for name, segs in stills.items() for a in segs]
for i in range(300):
    mbag, ma = moving[rng.integers(len(moving))]
    bag, a = pool_s[rng.integers(len(pool_s))]
    cases.append(dict(test='T1b', group='still', bag=bag, a=a, mbag=mbag, ma=ma, wheel=('spin', 'stalled')[i % 2], variants=allv))
for name, segs in stills.items():
    x = data[name]
    if len(x['imu']) < 100:
        continue
    ok = [a for a in segs if E.covered(E.times(x['imu']), a, a + 10.0)]
    if len(ok) > 15:
        ok = [ok[int(i)] for i in np.linspace(0, len(ok) - 1, 15)]
    for a in ok:
        cases += [dict(test='T3', group='still', bag=name, a=a, wz=wz, wheel=w, variants=['V0', 'Voff', 'R', 'ALL'])
                  for wz in (0.3, -0.3, 0.5, -0.5) for w in ('spin', 'stalled')]
key = lambda c: (c['test'], c['bag'], c['a'], c['wheel'], c.get('wz'), c.get('mbag'), c.get('ma'))
done = [key(json.loads(l)) for l in (d / 'cases.jsonl').read_text().splitlines() if l.endswith('}')]
from collections import Counter
left = Counter(key(c) for c in cases) - Counter(done)
todo = []
for c in cases:
    if left[key(c)] > 0:
        todo.append(c); left[key(c)] -= 1
print('전체', len(cases), '완료', len(done), '남음', len(todo), Counter((c['test'], c['bag']) for c in todo))
assert len(cases) == 1502
with open(sys.argv[2], 'x') as f:
    for c in todo:
        f.write(json.dumps(E.do_case(c)) + '\n'); f.flush()
print('끝')
