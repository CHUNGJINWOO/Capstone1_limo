#!/usr/bin/env python3
"""[d56] 이동·정지 시간, 선속도·각속도 분포 요약(wheel odom 기준, 참값 없음). 입력: sensor_stats 의 odom_vs_ekf.csv (5배 솎은 표본이므로 시간 가중은 간격으로 계산).
정의: 이동 = |vx|>0.02 또는 |wz|>0.05 (d53 검사기와 같은 문턱), 제자리 회전 = |vx|<0.02 이고 |wz|>=0.15. evo_venv python.
사용: motion_summary.py <H107 폴더> <MC 폴더> <새 출력 폴더>"""
import sys, json
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
out = Path(sys.argv[3]); out.mkdir(parents=True); res = {}
fig, ax = plt.subplots(2, 2, figsize=(11, 7))
for k, (nm, d) in enumerate({'H107 수동 12-05': sys.argv[1], 'MC 1층 자동 12-06': sys.argv[2]}.items()):
    a = np.genfromtxt(Path(d) / 'odom_vs_ekf.csv', delimiter=',', names=True); t = a['recv_t']; dt = np.diff(t, prepend=t[0]); dt = np.minimum(dt, 1.0)
    mov = (np.abs(a['odom_vx']) > 0.02) | (np.abs(a['odom_wz']) > 0.05); inpl = (np.abs(a['odom_vx']) < 0.02) & (np.abs(a['odom_wz']) >= 0.15)
    tot = dt.sum(); res[nm] = {'duration_s': round(float(t[-1] - t[0]), 1), 'moving_time_s': round(float(dt[mov].sum()), 1), 'still_time_s': round(float(dt[~mov].sum()), 1), 'moving_frac': round(float(dt[mov].sum() / tot), 3), 'inplace_rotation_time_s': round(float(dt[inpl].sum()), 1), 'inplace_frac': round(float(dt[inpl].sum() / tot), 3), 'max_vx': round(float(a['odom_vx'].max()), 3), 'max_abs_wz': round(float(np.abs(a['odom_wz']).max()), 3), 'plane_distance_m_sub5': round(float(np.hypot(np.diff(a['odom_x']), np.diff(a['odom_y'])).sum()), 1)}
    ax[0, k].hist(a['odom_vx'][mov], bins=80, color='tab:blue'); ax[0, k].set_title(f'{nm} — 이동 중 선속도 분포'); ax[0, k].set_xlabel('vx (m/s)')
    ax[1, k].hist(a['odom_wz'][mov], bins=80, color='tab:green'); ax[1, k].set_title('이동 중 각속도 분포'); ax[1, k].set_xlabel('wz (rad/s)'); ax[1, k].set_yscale('log')
fig.tight_layout(); fig.savefig(out / 'M1_speed_hist.png', dpi=170); fig.savefig(out / 'M1_speed_hist.svg')
json.dump(res, open(out / 'motion_summary.json', 'w'), indent=1, ensure_ascii=False); print(json.dumps(res, ensure_ascii=False, indent=1))
