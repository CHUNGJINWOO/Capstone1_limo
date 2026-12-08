#!/usr/bin/env python3
"""[Claude-06] '전진 중 forward_information < 0.01 또는 None → 정지' 규칙의 실기록 정지 빈도와 경계 사례(오프라인, 읽기 전용).
지표 함수는 safety/stall_motion.forward_information(01d2d403) 그대로. 전진 중 = 바퀴 vx > 0.05(실제 규칙은 명령 기준이므로 근사)."""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'safety'))
sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools'); sys.path.insert(0, str(HERE.parents[2] / 'd25_icp_ekf_20261201_C6i1/icp'))
import common as C, data, synth
from stall_motion import forward_information as fi, LOW_FORWARD_INFO as LOW

rows = []
for g, p in [('dev', x) for x in C.DEV_DRIVE] + [('held', x) for x in C.HELD_DRIVE]:
    scans, imu, odom, _ = data.load(p)
    t = np.array([s.t for s in scans])
    v = np.interp(t, odom[:, 0], odom[:, 1])
    val = [fi(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max) for s in scans]
    fwd = v > 0.05
    flag = np.array([x is None or x < LOW for x in val]) & fwd
    runs = []; n = 0
    for i, f in enumerate(flag):
        if f and (n == 0 or t[i] - t[i - 1] < 0.35):
            n += 1
        else:
            if n: runs.append(n)
            n = 1 if f else 0
    if n: runs.append(n)
    vals = np.array([x for x, m in zip(val, fwd) if m and x is not None])
    name = p.split('/')[-3] if 'bag' in p.split('/')[-2] else p.split('/')[-2]
    r = dict(bag=name[-30:], group=g, fwd_scans=int(fwd.sum()), flagged=int(flag.sum()), none=int(sum(1 for x, m in zip(val, fwd) if m and x is None)),
             info_p01=float(np.percentile(vals, 1)) if len(vals) else None, info_p50=float(np.median(vals)) if len(vals) else None,
             events=len(runs), events_ge2=sum(k >= 2 for k in runs), events_ge5=sum(k >= 5 for k in runs), longest=max(runs or [0]))
    rows.append(r)
    print(json.dumps(r), flush=True)
S = lambda k: sum(r[k] for r in rows)
print('합계 전진 스캔 %d | 정지 조건 %d (%.2f%%), None %d | 사건(연속 구간) %d, 2프레임 이상 %d, 5프레임 이상 %d' % (S('fwd_scans'), S('flagged'), 100 * S('flagged') / S('fwd_scans'), S('none'), S('events'), S('events_ge2'), S('events_ge5')))
print('== 경계 사례(합성·인공)')
ang = synth.ANG; base = dict(angle_min=float(ang[0]), angle_increment=float(ang[1] - ang[0]), range_min=0.01, range_max=64.0)
for name, w in (('평행 복도', 'corridor'), ('문 있는 복도', 'corridor_doors'), ('긴 벽+먼 벽', 'longwall'), ('방', 'room')):
    synth.SCEN['_f'] = (w, lambda t: (0.14 if t > 1 else 0, 0, 0, 0), 12, {})
    S_ = synth.generate('_f', 0)[0]
    a = [fi(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max) for s in S_]
    print('  %-12s 정지 조건 %3d/%d | 값 중앙 %s' % (name, sum(x is None or x < LOW for x in a), len(a), np.median([x for x in a if x is not None]) if any(x is not None for x in a) else None))
for name, r, kw in (('전부 0.16 m(가림)', np.full(242, 0.16), {}), ('전부 1.0 m', np.full(242, 1.0), {}), ('각도 증분 0', None, {'angle_increment': 0.0}),
                    ('각도 증분 NaN', None, {'angle_increment': float('nan')}), ('거리 전부 NaN', np.full(242, np.nan), {})):
    s = synth.generate('room_straight', 0)[0][5]
    x = fi(s.ranges if r is None else r, **dict(base, **kw))
    print('  %-16s info=%s → %s' % (name, None if x is None else round(x, 4), '정지' if x is None or x < LOW else '통과'))
json.dump(rows, open(sys.argv[1], 'x'), indent=1)
