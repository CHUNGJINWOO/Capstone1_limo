#!/usr/bin/env python3
"""참조 자세(SLAM)의 최종 지도 정합률 분포(worker와 같은 3x3 팽창 적중). 사용: python3 -s refq.py a.npz ..."""
import sys, math
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
for f in sys.argv[1:]:
    z = np.load(f); g = z['grid']; res = float(z['res']); o = z['origin']; d = g >= 65; e = d.copy()
    for a in (-1, 0, 1):
        for b in (-1, 0, 1): e |= np.roll(np.roll(d, a, 0), b, 1)
    rat = []
    for i in range(len(z['ranges'])):
        nb, a0, inc, rmin, rmax = z['meta'][i]; nb = int(nb); r = z['ranges'][i][:nb]; a = a0+inc*np.arange(nb); ok = np.isfinite(r) & (r > rmin) & (r < rmax*.98); x, y, th = z['ref'][i][:3]
        c = ((x+r[ok]*np.cos(a[ok]+th)-o[0])/res).astype(int); w = ((y+r[ok]*np.sin(a[ok]+th)-o[1])/res).astype(int); m = (c >= 0) & (c < g.shape[1]) & (w >= 0) & (w < g.shape[0]); h = np.zeros(len(c), bool); h[m] = e[w[m], c[m]]; rat.append(h.mean())
    rat = np.array(rat); sp = z['ref'][:, 6]
    print(f.split('/')[-1], 'n', len(rat), 'med %.2f p10 %.2f frac>=0.6 %.2f' % (np.median(rat), np.percentile(rat, 10), (rat >= .6).mean()), 'stationary frac %.2f' % (sp < .02).mean(), 'map', g.shape)
