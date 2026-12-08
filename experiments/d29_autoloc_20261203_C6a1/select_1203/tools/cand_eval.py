#!/usr/bin/env python3
"""후보 목록 규칙을 dump.py 결과에 적용해 '선택지로 믿을 수 있는가'를 센다. 사용: python3 cand_eval.py <runs 폴더> [min_ratio min_ray window]

규칙(후보로 보일 자격): 엄격 UNIQUE가 아닌 스캔에서 ratio ≥ min_ratio 이고 ray ≥ min_ray 이며 점수가 1위 - window 이내인 서로 다른 가설.
  하나도 없으면 후보 없음(억지로 만들지 않음). MAX_N개를 넘으면 후보 없음(너무 모호). 한 직선 위로 이어지는 '복도 능선'이면 후보 없음
  (점 몇 개로는 그 사이를 대표할 수 없다)."""
import json, math, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
from candidates import pick

if __name__ == '__main__':
    R = Path(sys.argv[1]); kw = {}
    if len(sys.argv) > 4: kw = dict(min_ratio=float(sys.argv[2]), min_ray=float(sys.argv[3]), window=float(sys.argv[4]))
    good = lambda h: h['err_m'] < .5 and h['err_deg'] < 15
    for f in sorted(R.glob('pos_*.json')):
        rows = [q for q in json.loads(f.read_text())['rows'] if q['ref_ratio'] >= .6]
        rej = [q for q in rows if q['status'] != 'UNIQUE']
        c = {'offered': 0, 'has_correct': 0, 'only_wrong': 0, 'corridor': 0, 'too_many': 0, 'none': 0, 'top_wrong_but_listed': 0}; n = {}
        for q in rej:
            why, L = pick(q['verified'], q['probes'], **kw)
            if why != 'OFFER':
                c[{'CORRIDOR': 'corridor', 'TOO_MANY': 'too_many', 'NONE': 'none'}[why]] += 1; continue
            c['offered'] += 1; n[len(L)] = n.get(len(L), 0) + 1
            if any(map(good, L)):
                c['has_correct'] += 1; c['top_wrong_but_listed'] += not good(L[0])
            else:
                c['only_wrong'] += 1
        print(f'{f.stem}: 기준일치 {len(rows)}, 엄격 UNIQUE {len(rows) - len(rej)}, 거부 {len(rej)} → {c}  후보수 {dict(sorted(n.items()))}')
    for f in sorted(R.glob('neg_*.json')):
        rows = json.loads(f.read_text())['rows']
        c = {'OFFER': 0, 'CORRIDOR': 0, 'TOO_MANY': 0, 'NONE': 0}
        for q in rows:
            if q['status'] == 'UNIQUE': continue
            c[pick(q['verified'], q['probes'], **kw)[0]] += 1
        print(f'{f.stem}(틀린 지도): {len(rows)}장, 후보를 보인 스캔 {c["OFFER"]}  {c}')
