#!/usr/bin/env python3
"""[d56] sensor_stats 결과(CSV/JSON)를 보고서용 그림으로. evo_venv python 으로 실행. 두 기록(H107 12-05 수동, MC 1층 12-06)을 나란히 비교한다.
그림은 PNG(고해상도)+SVG. 입력에 없는 값은 그리지 않는다. 사용: sensor_plots.py <H107 폴더> <MC 폴더> <새 출력 폴더>"""
import sys, json, csv
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
D = {'H107 수동 (12-05, 1,217 s)': Path(sys.argv[1]), 'MC 1층 자동맵핑 (12-06, 2,758 s)': Path(sys.argv[2])}; out = Path(sys.argv[3]); out.mkdir(parents=True)
C = ['tab:blue', 'tab:orange']
def save(fig, nm): fig.tight_layout(); fig.savefig(out / f'{nm}.png', dpi=170); fig.savefig(out / f'{nm}.svg'); plt.close(fig)
def ld(p, **k): return np.genfromtxt(p, delimiter=',', names=True, **k)
# 1. 토픽별 주기·최대 간격
fig, ax = plt.subplots(1, 2, figsize=(12, 5))
tops = ['/scan', '/imu', '/odom', '/odometry/filtered', '/tf', '/limo_status', '/safety/status', '/rec/rgb/compressed', '/rec/depth/compressed', '/camera/depth/camera_info']
for k, (nm, d) in enumerate(D.items()):
    rows = {r['topic']: r for r in csv.DictReader(open(d / 'topics.csv'))}
    x = np.arange(len(tops)) + k * 0.4 - 0.2
    ax[0].bar(x, [float(rows[t]['rate_hz']) if t in rows and rows[t]['rate_hz'] else 0 for t in tops], 0.4, color=C[k], label=nm)
    ax[1].bar(x, [float(rows[t]['max_gap_s']) if t in rows and rows[t]['max_gap_s'] else 0 for t in tops], 0.4, color=C[k], label=nm)
for a, yl, lg in ((ax[0], '평균 주기 (Hz)', True), (ax[1], '최대 수신 간격 (s)', False)):
    a.set_xticks(range(len(tops))); a.set_xticklabels(tops, rotation=60, ha='right', fontsize=7); a.set_ylabel(yl); a.grid(axis='y', alpha=.3)
ax[0].set_yscale('log'); ax[1].set_yscale('log'); ax[0].legend(fontsize=8); ax[0].set_title('토픽별 평균 주기'); ax[1].set_title('토픽별 최대 간격 (막대 없음 = 값 없음)')
save(fig, 'S1_topic_rates_gaps')
# 2. 수신 간격 CDF
fig, ax = plt.subplots(1, 4, figsize=(15, 3.8))
for a, tp, ttl in zip(ax, ['_scan', '_odom', '_imu', '_rec_rgb_compressed'], ['/scan', '/odom', '/imu', '/rec/rgb']):
    for k, (nm, d) in enumerate(D.items()):
        g = np.sort(np.genfromtxt(d / f'gaps{tp}.csv', skip_header=1)); a.plot(g * 1000, np.arange(1, len(g) + 1) / len(g), color=C[k], label=nm)
    a.set_xlabel('수신 간격 (ms)'); a.set_title(ttl + ' 간격 CDF'); a.grid(alpha=.3)
ax[0].set_ylabel('누적 비율'); ax[0].legend(fontsize=6)
save(fig, 'S2_interarrival_cdf')
# 3. RGB-깊이 헤더 시각 차
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for k, (nm, d) in enumerate(D.items()):
    x = np.genfromtxt(d / 'rgbd_diff.csv', skip_header=1) * 1000
    ax[0].hist(x, bins=60, alpha=.6, color=C[k], label=f'{nm}  |차| 중앙값 {np.median(np.abs(x)):.1f} ms, p95 {np.percentile(np.abs(x),95):.1f}')
    s = np.sort(np.abs(x)); ax[1].plot(s, np.arange(1, len(s) + 1) / len(s), color=C[k], label=f'최대 {s[-1]:.1f} ms')
ax[0].set_xlabel('가장 가까운 깊이 헤더 − RGB 헤더 (ms)'); ax[0].set_ylabel('프레임 수'); ax[0].legend(fontsize=7); ax[0].set_title('RGB-깊이 헤더 시각 차 (노출 시각의 증명 아님)')
ax[1].set_xlabel('|차이| (ms)'); ax[1].set_ylabel('누적 비율'); ax[1].legend(fontsize=7); ax[1].grid(alpha=.3); ax[1].set_title('|차이| CDF')
save(fig, 'S3_rgbd_header_diff')
# 4. IMU
fig, ax = plt.subplots(2, 2, figsize=(12, 6))
for k, (nm, d) in enumerate(D.items()):
    a = ld(d / 'imu.csv'); t = a['recv_t'] - a['recv_t'][0]
    ax[0, k].plot(t, a['gz'], lw=.3, color='tab:green'); ax[0, k].set_title(nm + ' — 각속도 gz (rad/s)', fontsize=9); ax[0, k].set_xlabel('s')
    ax[1, k].boxplot([a['ax'], a['ay'], a['az']], tick_labels=['ax', 'ay', 'az'], showfliers=False); ax[1, k].set_ylabel('가속도 (m/s²)'); ax[1, k].set_title(f"az 중앙값 {np.median(a['az']):.2f}, gz 표준편차 {np.std(a['gz']):.3f}", fontsize=9)
save(fig, 'S4_imu')
# 5. 바퀴 odom vs EKF
fig, ax = plt.subplots(1, 3, figsize=(15, 4))
for k, (nm, d) in enumerate(D.items()):
    a = ld(d / 'odom_vs_ekf.csv'); ax[0].scatter(a['odom_vx'], a['ekf_vx'], s=1, alpha=.2, color=C[k], label=nm)
    ax[1].hist(a['ekf_wz'] - a['odom_wz'], bins=100, alpha=.6, color=C[k], range=(-0.3, 0.3), label=f"평균 {np.mean(a['ekf_wz']-a['odom_wz']):.3f}")
    d_ = np.hypot(np.diff(a['odom_x']), np.diff(a['odom_y'])).sum(); e_ = np.hypot(np.diff(a['ekf_x']), np.diff(a['ekf_y'])).sum()
    ax[2].bar([k * 2, k * 2 + 1], [d_, e_], color=[C[k], 'gray']); ax[2].text(k * 2, d_, f'{d_:.0f}', ha='center', va='bottom', fontsize=8); ax[2].text(k * 2 + 1, e_, f'{e_:.0f}', ha='center', va='bottom', fontsize=8)
ax[0].set_xlabel('wheel odom vx (m/s)'); ax[0].set_ylabel('EKF vx (m/s)'); ax[0].set_title('선속도 비교(시간 보간)'); ax[0].legend(fontsize=7)
ax[1].set_xlabel('EKF wz − wheel wz (rad/s)'); ax[1].set_title('각속도 차 히스토그램'); ax[1].legend(fontsize=7)
ax[2].set_xticks([0, 1, 2, 3]); ax[2].set_xticklabels(['H107\nwheel', 'H107\nEKF', 'MC1F\nwheel', 'MC1F\nEKF']); ax[2].set_ylabel('누적 평면 이동량 (m, 5배 솎아 계산)'); ax[2].set_title('누적 이동량 (추정, 참값 없음)')
save(fig, 'S5_odom_vs_ekf')
# 6. LiDAR
fig, ax = plt.subplots(1, 3, figsize=(15, 4))
for k, (nm, d) in enumerate(D.items()):
    s = ld(d / 'scan_stats.csv'); r = np.load(d / 'scan_ranges_sample.npy')
    ax[0].hist(r, bins=80, range=(0, 12), alpha=.6, color=C[k], density=True, label=nm); ax[1].plot((s['recv_t'] - s['recv_t'][0]) / 60, s['valid_frac'], lw=.5, color=C[k]); ax[2].boxplot([s['min_m'][np.isfinite(s['min_m'])]], positions=[k], widths=.5, showfliers=False)
ax[0].set_xlabel('측정 거리 (m)'); ax[0].set_title('LiDAR 거리 분포(유한값, 표본)'); ax[0].legend(fontsize=7); ax[1].set_xlabel('분'); ax[1].set_ylabel('유효 빔 비율'); ax[1].set_title('스캔당 유효 빔 비율'); ax[2].set_xticks([0, 1]); ax[2].set_xticklabels(['H107', 'MC1F']); ax[2].set_ylabel('스캔 최근접 거리 (m)'); ax[2].set_title('스캔당 최근접 거리 박스')
save(fig, 'S6_lidar')
# 7. 깊이
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for k, (nm, d) in enumerate(D.items()):
    j = json.load(open(d / 'depth_stats.json')); e = np.array(j['bin_edges_m']); h = np.array(j['hist_valid_pixels']); ax[0].step(e[:-1], h / h.sum(), where='post', color=C[k], label=f"{nm} (표본 {j['frames_sampled']}프레임)")
    f = ld(d / 'depth_valid_frac.csv'); ax[1].boxplot([f['valid_pixel_frac']], positions=[k], widths=.5, showfliers=False)
ax[0].set_xlabel('유효 깊이 값 (m)'); ax[0].set_ylabel('유효 픽셀 비율'); ax[0].legend(fontsize=7); ax[0].set_title('유효 깊이 분포(거리 구간 0.25 m)'); ax[1].set_xticks([0, 1]); ax[1].set_xticklabels(['H107', 'MC1F']); ax[1].set_ylabel('프레임당 유효 픽셀 비율'); ax[1].set_title('유효 픽셀 비율 (표본, 압축 깊이)')
save(fig, 'S7_depth')
print('ok')
