#!/usr/bin/env python3
"""[Claude-06] >40 ms 응답의 '보낸 벽시계 시각'(수신 − RTT) 위상(1 s, 2 s 주기) 분포. 한 위상에 몰리면 주기적 원인. 읽기만."""
import glob, re, sys
import numpy as np
W = sys.argv[1]
for f in sorted(glob.glob(W + '/matrix_*/C*.ping_lan.txt')) + [W + '/ping_laptop_gw_events.txt']:
    d = re.findall(r'\[([\d.]+)\].*?icmp_seq=(\d+).*?time=([\d.]+) ms', open(f).read())
    if len(d) < 100:
        continue
    t = np.array([float(x[0]) for x in d]); r = np.array([float(x[2]) for x in d])
    send = t - r / 1000.0; bad = r > 40
    out = []
    for period in (1.0, 2.0):
        ph = np.mod(send, period); nb = int(period * 5)
        frac = [bad[(ph >= k * period / nb) & (ph < (k + 1) * period / nb)].mean() for k in range(nb)]
        k = int(np.argmax(frac))
        # 위상 집중도(원형 평균 길이, 0=고름) 와 무작위 섞기 99분위
        ang = 2 * np.pi * ph / period
        R = abs(np.exp(1j * ang[bad]).mean()) if bad.sum() > 3 else 0
        rng = np.random.default_rng(1)
        null = [abs(np.exp(1j * rng.choice(ang, bad.sum(), replace=False)).mean()) for _ in range(2000)]
        out.append('주기 %.0f s: 집중도 %.2f (무작위 99%% %.2f) 최대 칸 %.1f–%.1f s %.0f%% / 전체 %.0f%%' % (period, R, np.percentile(null, 99), k * period / nb, (k + 1) * period / nb, 100 * frac[k], 100 * bad.mean()))
    # 지연된 응답의 도착 시각이 몰리는지
    ang = 2 * np.pi * np.mod(t[bad], 1.0)
    Rr = abs(np.exp(1j * ang).mean()) if bad.sum() > 3 else 0
    print('%-34s %s | %s | 도착 시각 1 s 집중도 %.2f' % ('/'.join(f.split('/')[-2:]).replace('.ping_lan.txt', '')[-34:], out[0], out[1], Rr))
