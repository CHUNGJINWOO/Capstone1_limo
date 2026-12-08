"""난수 씨앗·문턱·중앙 폭 민감도(robust 방식, 중앙·근거리 창). 사용: python3 -s -B sens.py"""
import math
import numpy as np
import floor_fit as F
for name, folder in F.BAGS.items():
    if name in ('1201_1907', '1201_1958'):
        continue
    stack, info, tf, frame, db, *_ = F.load(folder, 60)
    med = F.median_depth(stack); T = F.to_link(tf, frame); P, z, u, v = F.points(med, info, T)
    shape = (med.shape[0] // 2 + 1, med.shape[1] // 2 + 1)
    out = {}
    for win, lo, hi in (('near', 0.30, 0.70), ('all', 0.25, 1.80)):
        a = []
        for seed in range(5):
            for half in (0.2, 0.3, 0.45):
                sel = (v >= med.shape[0] * 0.5) & (P[:, 0] >= lo) & (P[:, 0] < hi) & (np.abs(P[:, 1]) < half)
                for method in ('mid8', 'robust'):
                    r = F.fit(P, z, u, v, sel, method, np.random.default_rng(seed), shape)
                    if r: a.append((r['pitch'], r['height'] * 1000))
        a = np.array(a)
        print('%-14s %-4s 30가지 설정: pitch %.2f~%.2f° (중앙 %.2f) | h %.0f~%.0f mm (중앙 %.0f)' % (name, win, a[:, 0].min(), a[:, 0].max(), np.median(a[:, 0]), a[:, 1].min(), a[:, 1].max(), np.median(a[:, 1])))
