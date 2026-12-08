#!/usr/bin/env python3
"""[Claude-06 12-03] 후보 규칙(candidates.pick 기본값)의 전체 합계. 사용: python3 cand_summary.py <runs 폴더>"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from candidates import pick
R = Path(sys.argv[1]); good = lambda h: h['err_m'] < .5 and h['err_deg'] < 15
out = {}
for group, files in (('dev(1층 mc1)', ['pos_mc1']), ('holdout(2층 mc2b+mc2d)', ['pos_mc2b', 'pos_mc2d'])):
    c = dict(rejected=0, offered=0, correct_in_list=0, only_wrong=0)
    for f in files:
        for q in json.loads((R / (f + '.json')).read_text())['rows']:
            if q['ref_ratio'] < .6 or q['status'] == 'UNIQUE': continue
            c['rejected'] += 1; why, L = pick(q['verified'], q['probes'])
            if why == 'OFFER':
                c['offered'] += 1; c['correct_in_list' if any(map(good, L)) else 'only_wrong'] += 1
    out[group] = c
w = {}
for f in sorted(R.glob('neg_*.json')):
    rows = json.loads(f.read_text())['rows']
    w[f.stem] = (sum(q['status'] != 'UNIQUE' and pick(q['verified'], q['probes'])[0] == 'OFFER' for q in rows), len(rows), sum(q['status'] == 'UNIQUE' for q in rows))
out['wrong_map(offer, scans, strict_unique)'] = w
out['wrong_map_total'] = [sum(v[i] for v in w.values()) for i in range(3)]
print(json.dumps(out, ensure_ascii=False, indent=1))
