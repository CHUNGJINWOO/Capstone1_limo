#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): map←base(게이트 localization), LiDAR odom, 참값을 맞춰 map←odom 보정의 갱신 시점과
저장 직전 방향 오차의 출처를 계산한다. 사용: python3 -B yaw_trace.py <reval_v85 폴더>"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
deg = math.degrees
for run in sorted((ROOT / 'runs').iterdir()):
    if not (run / 'odom_lidar.csv').is_file() or not (run / 'cli_save' / 'before.json').is_file():
        continue
    load = lambda n: [[float(v) for v in x.split(',')][:4] for x in (run / n).read_text().split()]
    gt, od = load('gt.csv'), load('odom_lidar.csv')
    near = lambda a, k, t: a[min(bisect.bisect_left(k, t), len(a) - 1)]
    gk, ok = [r[0] for r in gt], [r[0] for r in od]
    states = {}
    for x in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(x)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    t0 = states['RUNNING']
    rows = []
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(x)
        if d['topic'] != 'gate':
            continue
        p = (d['data'].get('localization') or {}).get('pose')
        if not p or d['t'] < t0:
            continue
        t = d['t']
        o, g = near(od, ok, t), near(gt, gk, t)
        cyaw = wrap(p[2] - o[3])                                   # map←odom 회전
        c, s = math.cos(cyaw), math.sin(cyaw)
        cx, cy = p[0] - (c * o[1] - s * o[2]), p[1] - (s * o[1] + c * o[2])
        rows.append({'t': t - t0, 'p': p, 'o': o[1:], 'g': g[1:], 'corr': (cx, cy, cyaw), 'yerr': wrap(p[2] - g[3]),
                     'perr': math.hypot(p[0] - g[1], p[1] - g[2])})
    # 보정 갱신: map←odom이 눈에 띄게 바뀐 표본(회전 1° 또는 이동 5 cm). 게이트 자세와 odom의 시각 차 때문에 회전 중의 작은 흔들림은 거른다.
    upd, last = [], rows[0]['corr']
    for i, r in enumerate(rows[1:], 1):
        c = r['corr']
        still = abs(wrap(r['g'][2] - rows[i - 1]['g'][2])) < 0.01
        if still and (abs(wrap(c[2] - last[2])) > math.radians(1.0) or math.hypot(c[0] - last[0], c[1] - last[1]) > 0.05):
            upd.append((r['t'], deg(wrap(c[2] - last[2])), math.hypot(c[0] - last[0], c[1] - last[1])))
            last = c
    end = rows[-1]
    # 마지막으로 참값이 움직인 시각(2 cm 또는 3°)
    k = len(rows) - 1
    while k > 0 and math.hypot(rows[k - 1]['g'][0] - end['g'][0], rows[k - 1]['g'][1] - end['g'][1]) < 0.02 and abs(wrap(rows[k - 1]['g'][2] - end['g'][2])) < math.radians(3):
        k -= 1
    # 마지막 방향 오차가 처음 지금 값(±1.5°) 근처에 머문 시작
    j = len(rows) - 1
    while j > 0 and abs(wrap(rows[j - 1]['yerr'] - end['yerr'])) < math.radians(1.5):
        j -= 1
    a, b = rows[j], rows[max(j - 25, 0)]                          # 오차가 굳기 약 5 s 전과 굳은 시점
    odo_turn = deg(wrap(a['o'][2] - b['o'][2]))
    gt_turn = deg(wrap(a['g'][2] - b['g'][2]))
    print('%-16s end yerr %6.1f deg perr %.2f m | err held since %4.0f s (of %4.0f) | gt still since %4.0f s | 5s before: gt turn %6.1f odom turn %6.1f corr %6.1f -> %6.1f | corr updates %d last %s'
          % (run.name, deg(end['yerr']), end['perr'], a['t'], end['t'], rows[k]['t'], gt_turn, odo_turn, deg(b['corr'][2]), deg(a['corr'][2]), len(upd),
             None if not upd else (round(upd[-1][0]), round(upd[-1][1], 1), round(upd[-1][2], 2))))
