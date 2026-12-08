#!/usr/bin/env python3
"""replay_ekf 결과 요약: 입력 단절(160 s) 동안과 복구 뒤의 위치 변화·속도. 사용: analyse.py <결과 json ...>"""
import json, math, sys
GAP0, GAP1 = 1796278243.6, 1796278403.7   # rosbag의 /odom 단절 15:10:43.6~15:13:23.7
for f in sys.argv[1:]:
    d = json.load(open(f)); r = d['rows']
    def at(t):
        x = [a for a in r if a[0] <= t]
        return x[-1] if x else None
    a = at(GAP0); out = [f.split('/')[-1], 'pre-gap x %.2f y %.2f vx %.3f' % (a[1], a[2], a[4])]
    for dt in (10, 60, 159):
        b = at(GAP0 + dt); out.append('+%ds moved %.2f m vx %.3f (last pub %.1fs)' % (dt, math.hypot(b[1] - a[1], b[2] - a[2]), b[4], b[0] - GAP0))
    c = at(GAP1 + 10); out.append('recover+10s moved %.2f m from pre-gap, vx %.3f' % (math.hypot(c[1] - a[1], c[2] - a[2]), c[4]))
    out.append('msgs in gap %d' % sum(GAP0 + 1 < x[0] < GAP1 for x in r))
    print(' | '.join(out))
