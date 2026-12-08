#!/usr/bin/env python3
"""[Claude-06] 실행별: 보낸 벽시계 위상 0.85–1.0 s 안/밖의 >40 ms 비율과 지연 중앙값. 위상 구간은 합친 자료에서 고른 것(탐색)이며,
10:00 무렵과 다른 날 자료가 있으면 같은 구간을 그대로 적용해 확인한다. 읽기만. 사용: python3 -I ping_phase_perrun.py <ping 파일...>"""
import re, sys
import numpy as np
n_up = 0; n = 0
for f in sys.argv[1:]:
    d = re.findall(r'\[([\d.]+)\].*?icmp_seq=(\d+).*?time=([\d.]+) ms', open(f, errors='replace').read())
    if len(d) < 100:
        continue
    t = np.array([float(x[0]) for x in d]); r = np.array([float(x[2]) for x in d]); ph = np.mod(t - r / 1000, 1.0)
    m = ph >= 0.85
    a, b = 100 * np.mean(r[m] > 40), 100 * np.mean(r[~m] > 40)
    n += 1; n_up += a > b
    print('%-52s n=%5d 안 %5.1f%% (p50 %5.1f) 밖 %5.1f%% (p50 %5.1f) 배 %.1f' % ('/'.join(f.split('/')[-2:])[-52:], len(r), a, np.median(r[m]), b, np.median(r[~m]), a / max(b, 0.1)))
print('안 > 밖: %d / %d 파일' % (n_up, n))
