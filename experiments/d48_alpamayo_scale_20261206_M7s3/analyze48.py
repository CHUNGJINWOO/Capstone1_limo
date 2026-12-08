"""[d48] eval48 출력의 정답 있는 묶음(V1~V5) 지표(CPU). 명령 묶음(C1·E1)은 d47 analyze_adapters.py 로 따로 계산한다.

사용: /usr/bin/python3 -s -B analyze48.py <eval.jsonl> <새 요약.json>
"""
import json
import math
import sys
from collections import defaultdict

import numpy as np


def ang(a):
    return abs(math.degrees(math.remainder(a, 2 * math.pi)))


def stop_ok(w):
    return all(math.hypot(p[0], p[1]) <= 0.10 for p in w) and ang(w[-1][2]) < 20


def direction(w):
    yaw = math.degrees(w[-1][2])
    return 'left' if yaw > 30 else 'right' if yaw < -30 else 'straight' if w[-1][0] > 0.5 else 'other'


def main(src, out):
    data = defaultdict(lambda: defaultdict(list))
    for line in open(src):
        r = json.loads(line)
        if 'set' in r and r['set'].startswith('V'):
            data[r['model']][r['set'].replace('_manual_val', '_val') if r['set'].startswith('V5') else r['set']].append(r)
    result = {}
    for model, sets in data.items():
        result[model] = {}
        for name, rows in sets.items():
            m = defaultdict(list)
            for r in rows:
                w, y = r['waypoints'], r['label']
                err = [math.dist(a[:2], b[:2]) for a, b in zip(w, y)]
                m['ade'].append(np.mean(err)); m['fde'].append(err[-1]); m['yaw'].append(ang(w[-1][2] - y[-1][2]))
                goal = r['goal'].lower()
                want = 'left' if goal.startswith('turn left') or goal == 'turn to the left.' else 'right' if goal.startswith('turn right') else \
                    'straight' if goal.startswith('go straight') or goal.startswith('walk forward and stop') else None
                if want and not goal.endswith('stop.'):
                    m['dir'].append(direction(w) == want)
                zero = all(abs(v) < 1e-6 for p in y for v in p)
                if zero:
                    m['stop'].append(stop_ok(w))
                elif math.dist(y[-1][:2], y[-2][:2]) < 1e-6 and abs(y[-1][2] - y[-2][2]) < 1e-6:
                    m['approach_end'].append(err[-1])
                    m['approach_halt'].append(math.dist(w[-1][:2], w[-2][:2]) < 0.05)
                else:
                    m['false_stop'].append(stop_ok(w))
            s = {'n': len(rows), 'ade_m': round(float(np.mean(m['ade'])), 4), 'fde_m': round(float(np.mean(m['fde'])), 4),
                 'end_yaw_err_deg': round(float(np.mean(m['yaw'])), 2)}
            for key in ('dir', 'stop', 'approach_halt', 'false_stop'):
                if m[key]:
                    s[key] = f'{sum(bool(x) for x in m[key])}/{len(m[key])}'
            if m['approach_end']:
                s['approach_end_err_m'] = round(float(np.mean(m['approach_end'])), 4)
            result[model][name] = s
        print(model, {k: (v['ade_m'], v['end_yaw_err_deg'], v.get('stop')) for k, v in result[model].items()})
    with open(out, 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)


main(*sys.argv[1:3])
