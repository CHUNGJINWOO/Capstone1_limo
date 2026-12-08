#!/usr/bin/env python3
"""[Claude-06] ping -D 원자료의 시간 구조(읽기만): 구간별 >40 ms, 10 s 창 전부 ≤40 ms 비율(게이트의 10 s 연속에 대응하는 실제 비율),
급등 묶음 길이, 자기상관(1~60 s 지연). 사용: python3 -I ping_time.py <W 폴더>"""
import glob, re, sys
import numpy as np
W = sys.argv[1]
for f in sorted(glob.glob(W + '/matrix_*/C*.ping_lan.txt')):
    d = re.findall(r'\[([\d.]+)\].*icmp_seq=(\d+).*time=([\d.]+) ms', open(f).read())
    if len(d) < 100:
        continue
    t = np.array([float(x[0]) for x in d]); seq = np.array([int(x[1]) for x in d]); r = np.array([float(x[2]) for x in d])
    t0 = t[0] - (seq[0] - 1) * 0.2
    lost = seq.max() - len(seq)
    bad = r > 40
    seg = lambda a, b: 100 * bad[(t - t0 >= a) & (t - t0 < b)].mean() if ((t - t0 >= a) & (t - t0 < b)).any() else float('nan')
    # 10 s 창(1 s 간격): 응답이 있는 ping 모두 ≤40 ms
    win = [not bad[(t >= s) & (t < s + 10)].any() and ((t >= s) & (t < s + 10)).sum() >= 45 for s in np.arange(t[0], t[-1] - 10, 1.0)]
    runs = []; c = 0
    for b in bad:
        if b: c += 1
        elif c: runs.append(c); c = 0
    if c: runs.append(c)
    # 1 s 칸별 초과 비율의 자기상관
    bins = np.floor(t - t[0]).astype(int); x = np.array([bad[bins == k].mean() if (bins == k).any() else 0.0 for k in range(bins.max() + 1)])
    x = x - x.mean(); ac = [float(np.dot(x[:-k], x[k:]) / np.dot(x, x)) for k in range(1, min(61, len(x) // 2))]
    k = int(np.argmax(ac[1:])) + 2 if len(ac) > 2 else 0
    name = '/'.join(f.split('/')[-2:]).replace('.ping_lan.txt', '')
    print('%-40s n=%d 손실 %d | >40 전체 %.1f%% (0-20s %.1f, 20-40 %.1f, 40-90 %.1f) | 10 s 창 전부≤40: %.1f%% (%d창) | 묶음 중앙 %.0f 최대 %d(=%.1f s) | ac1 %.2f ac최대(2~60s) %.2f@%ds' % (
        name, len(r), lost, 100 * bad.mean(), seg(0, 20), seg(20, 40), seg(40, 90), 100 * np.mean(win) if win else float('nan'), len(win),
        np.median(runs) if runs else 0, max(runs) if runs else 0, 0.2 * (max(runs) if runs else 0), ac[0], ac[k - 1] if k else 0, k))
