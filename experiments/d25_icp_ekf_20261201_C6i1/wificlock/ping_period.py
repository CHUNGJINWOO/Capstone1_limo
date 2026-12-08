#!/usr/bin/env python3
"""[Claude-06] (1) 2 Hz로 솎은 ping에서 10 s 창(20개) 전부 ≤40 ms 비율 — 독립 가정과 비교. (2) >40 ms 표시열의 주파수 성분(0.05~2.4 Hz). 읽기만."""
import glob, re, sys
import numpy as np
W = sys.argv[1]
files = sorted(glob.glob(W + '/matrix_*/C*.ping_lan.txt')) + [W + '/ping_laptop_gw_events.txt']
for f in files:
    d = re.findall(r'(?:\[([\d.]+)\].*?)?icmp_seq=(\d+).*?time=([\d.]+) ms', open(f).read())
    if len(d) < 100:
        continue
    seq = np.array([int(x[1]) for x in d]); r = np.array([float(x[2]) for x in d])
    has_t = d[0][0] != ''
    head = open(f).readline()
    dt = 0.2
    if has_t:
        t = np.array([float(x[0]) for x in d]); dt = float(np.median(np.diff(t) / np.maximum(np.diff(seq), 1)))
    full = np.full(seq.max(), np.nan); full[seq - 1] = r
    bad = (full > 40) | np.isnan(full)
    step = 0.5 / dt
    out = []
    for phase in range(max(1, int(round(step)))):
        idx = np.round(np.arange(phase, len(full), step)).astype(int); idx = idx[idx < len(full)]
        b = bad[idx]
        if len(b) >= 40:
            out.append((np.mean([not b[i:i + 20].any() for i in range(len(b) - 19)]), (1 - b.mean()) ** 20))
    x = bad.astype(float); x -= x.mean()
    n = len(x); sp = np.abs(np.fft.rfft(x)) ** 2; fr = np.fft.rfftfreq(n, dt)
    band = (fr >= 0.05) & (fr <= 2.4)
    top = fr[band][np.argsort(sp[band])[::-1][:3]]; ratio = sp[band].max() / np.median(sp[band])
    name = '/'.join(f.split('/')[-2:]).replace('.ping_lan.txt', '')
    o = np.mean(out, axis=0) if out else (np.nan, np.nan)
    print('%-42s dt %.2f s | 2 Hz·20개 전부 ≤40: 실제 %.1f%% 독립가정 %.1f%% | 강한 주파수 %s Hz (최대/중앙 %.0f)' % (name[-42:], dt, 100 * o[0], 100 * o[1], ' '.join('%.2f' % v for v in top), ratio))
