#!/usr/bin/env python3
"""[Claude-06] 모든 ping 원자료를 합쳐 '보낸 벽시계 시각'의 1 s 안 위상(50 ms 칸)별 >40 ms 비율과 지연 분포. 읽기만."""
import glob, re, sys
import numpy as np
W = sys.argv[1]
def load(f):
    d = re.findall(r'\[([\d.]+)\].*?icmp_seq=(\d+).*?time=([\d.]+) ms', open(f).read())
    t = np.array([float(x[0]) for x in d]); r = np.array([float(x[2]) for x in d])
    return t - r / 1000, r
groups = {'matrix(LIMO)': sorted(glob.glob(W + '/matrix_*/C0*.ping_lan.txt') + glob.glob(W + '/matrix_*/C1*.ping_lan.txt') + glob.glob(W + '/matrix_*/C2*.ping_lan.txt')),
          'matrix Depth(LIMO)': sorted(glob.glob(W + '/matrix_*/C3*.ping_lan.txt') + glob.glob(W + '/matrix_*/C4*.ping_lan.txt')),
          'laptop→게이트웨이': [W + '/ping_laptop_gw_events.txt']}
for g, fs in groups.items():
    s = np.concatenate([load(f)[0] for f in fs]); r = np.concatenate([load(f)[1] for f in fs])
    ph = np.mod(s, 1.0); b = np.floor(ph * 20).astype(int)
    print('== %s: 파일 %d, 표본 %d, 전체 >40 %.1f%%' % (g, len(fs), len(r), 100 * np.mean(r > 40)))
    for k in range(20):
        m = b == k
        if m.sum():
            print('   %.2f–%.2f s n=%4d >40 %5.1f%% p50 %6.1f p90 %6.1f %s' % (k / 20, (k + 1) / 20, m.sum(), 100 * np.mean(r[m] > 40), np.median(r[m]), np.percentile(r[m], 90), '#' * int(np.mean(r[m] > 40) * 60)))
    for lo, hi in ((0.80, 1.00),):
        m = (ph >= lo) & (ph < hi)
        print('   %.2f–%.2f s 안/밖 >40: %.1f%% / %.1f%% ' % (lo, hi, 100 * np.mean(r[m] > 40), 100 * np.mean(r[~m] > 40)))
