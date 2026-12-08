#!/usr/bin/env python3
"""알려진 거리의 평판(줄자로 렌즈~평판 수직 거리 측정)에서 Depth 측정값을 비교해 *Depth 스케일 편향*을 구한다. 입력은 fit_ground_plane.py 와 같은 npz.
사용: compare_depth_distance.py --npz board.npz --true-m 1.00 [--roi 0.4,0.6,0.4,0.6]   → 중앙 ROI 중앙값, 비 = 측정/실제(0.906 이면 짧게 측정)"""
import argparse, numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('--npz', required=True); ap.add_argument('--true-m', type=float, required=True); ap.add_argument('--roi', default='0.4,0.6,0.4,0.6'); a = ap.parse_args()
z = np.load(a.npz); d = z['depth'].astype(float) * 0.001; H, W = d.shape; r = [float(x) for x in a.roi.split(',')]
roi = d[int(r[0] * H):int(r[1] * H), int(r[2] * W):int(r[3] * W)]; v = roi[(roi > 0.15) & (roi < 4)]
print(f'ROI 유효 {v.size}점, 중앙값 {np.median(v):.4f} m, 표준편차 {v.std()*1000:.1f} mm, 실제 {a.true_m} m → 비(측정/실제) {np.median(v)/a.true_m:.4f}  (평판이 광축에 수직일 때만 유효)')
