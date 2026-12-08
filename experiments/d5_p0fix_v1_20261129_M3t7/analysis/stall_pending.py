"""Gazebo 실행의 gate_status.csv(탭: 벽시각, Safety Gate 상태 JSON)에서 STALL_PENDING 구간을 집계한다(읽기 전용).
SP1은 새 arm·새 목표·맵핑 start/resume에 state=NORMAL을 요구하므로, 이 구간에 온 요청은 거부된다."""
import glob
import json
import sys
from pathlib import Path

EXP = Path(__file__).resolve().parents[2]
rows_all, episodes = 0, []
per = []
for path in sorted(glob.glob(str(EXP / 'd5_*/runs/*/gate_status.csv'))):
    rows = []
    for line in open(path):
        try:
            t, j = line.rstrip('\n').split('\t', 1)
            rows.append((float(t), json.loads(j)))
        except ValueError:
            continue
    drive = [r for r in rows if abs(r[1].get('cmd_vx_in') or 0) > 0.02]
    ep, start = [], None
    for i, (t, d) in enumerate(rows):
        s = d.get('state')
        if s == 'STALL_PENDING' and start is None:
            prev = rows[max(0, i - 10):i]
            start = (t, d, not any(abs(p[1].get('cmd_vx_in') or 0) > 0.02 for p in prev[-5:]))
        elif s != 'STALL_PENDING' and start is not None:
            ep.append({'dur_s': t - start[0], 'next': s, 'from_rest': start[2], 'cmd': start[1].get('cmd_vx_in'),
                       'wheel': start[1].get('wheel_vx'), 'lidar': start[1].get('lidar_speed')})
            start = None
    if not rows:
        continue
    dt = (rows[-1][0] - rows[0][0]) / max(1, len(rows) - 1)
    pend = sum(r[1].get('state') == 'STALL_PENDING' for r in rows)
    name = '/'.join(path.split('/')[-4:-1:2]).replace('_2026', ' ').split(' ')[0] + '/' + path.split('/')[-2]
    per.append((name, len(rows), len(drive), pend, len(ep), round(dt, 3)))
    episodes += ep
print('run | status rows | driving rows | pending rows | episodes | mean row period s')
for p in per:
    print(' | '.join(map(str, p)))
tot_drive, tot_pend = sum(p[2] for p in per), sum(p[3] for p in per)
d = sorted(e['dur_s'] for e in episodes)
q = lambda f: round(d[min(len(d) - 1, int(f * len(d)))], 2) if d else None
print('\nTOTAL runs=%d episodes=%d pending/driving=%.1f%% dur_s p50=%s p90=%s max=%s' % (len(per), len(d), 100 * tot_pend / max(1, tot_drive), q(.5), q(.9), q(.999)))
from collections import Counter
print('next state:', Counter(e['next'] for e in episodes))
print('onset from rest (no drive command in previous 5 rows):', Counter(e['from_rest'] for e in episodes))
print('sample onsets:', [(round(e['dur_s'], 2), e['cmd'], e['wheel'], e['lidar'], e['next']) for e in episodes[:10]])
