#!/usr/bin/env python3
"""[d56] 최종 결과보고서 보강용 그림 합성. 기존 d56 산출물(h107_3d_r3, sensors_*, motion_r1)만 읽고 새 폴더에 쓴다.

학습 메모
  * 3D 그림: 정사영 위·사선 투영 PNG(h107_3d_r3, 픽셀 한 칸 = 0.02/3 m 평면 투영)에 라벨·범례·축척 막대를 PIL 로 얹는다. 점군 값은 바꾸지 않는다.
  * 센서 그림: topics.csv(평균 주기), rgbd_diff.csv(깊이-RGB 헤더 시각 차). 두 기록의 길이가 달라 히스토그램 대신 누적분포(CDF)로 비교한다.
  * 이동/정지: motion_r1/motion_summary.json 의 값만 쓴다.
사용: evo_venv/bin/python report_figs.py <d56 폴더> <새 출력 폴더>
"""
import sys, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']; plt.rcParams['axes.unicode_minus'] = False; plt.rcParams['font.size'] = 11
base, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True)
R3 = base / 'runs/h107_3d_r3'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
def font(sz): return ImageFont.truetype(FONT, sz)
def labeled(img, text, sz=64):
    """이미지 위에 흰 띠를 붙이고 (가) 같은 설명 글자를 쓴다."""
    f = font(sz); h = sz + 40; canvas = Image.new('RGB', (img.width, img.height + h), 'white'); canvas.paste(img, (0, h))
    ImageDraw.Draw(canvas).text((30, 14), text, fill='black', font=f); return canvas
def stack(imgs):
    w = max(i.width for i in imgs); H = sum(i.height for i in imgs); c = Image.new('RGB', (w, H), 'white'); y = 0
    for i in imgs: c.paste(i, ((w - i.width) // 2, y)); y += i.height
    return c
def scalebar(img, px_per_m, m=1.0, pos='br'):
    d = ImageDraw.Draw(img); L = int(px_per_m * m); x1 = img.width - 120; x0 = x1 - L; y = img.height - 110
    d.line([(x0, y), (x1, y)], fill='black', width=14); d.line([(x0, y - 22), (x0, y + 22)], fill='black', width=8); d.line([(x1, y - 22), (x1, y + 22)], fill='black', width=8)
    d.text((x0 + L // 2 - 40, y - 110), f'{m:g} m', fill='black', font=font(56))
# 1) 사선 시점 두 장
a = Image.open(R3 / 'iso_b_rgb.png').convert('RGB'); b = Image.open(R3 / 'iso_a_rgb.png').convert('RGB')
stack([labeled(a, '(가) 사선 시점 1 — 방위각 120°, 내려다보는 각 55°'), labeled(b, '(나) 사선 시점 2 — 방위각 30°, 내려다보는 각 55°')]).save(out / 'F10_3d_oblique.png')
# 2) 평면 투영(RGB) + 축척
img = Image.open(R3 / 'top_rgb.png').convert('RGB'); scalebar(img, 150.0); labeled(img, '위에서 본 평면 투영(RGB). 같은 칸에서는 가장 높은 점의 색이 보인다').save(out / 'F11_top_rgb.png')
# 3) 높이색 + 옆면 + 색 막대
meta = json.load(open(R3 / 'meta.json')); lo, hi = meta['z_p5'], meta['z_p995']
img = Image.open(R3 / 'top_height.png').convert('RGB'); scalebar(img, 150.0)
bar = Image.new('RGB', (900, 90), 'white'); t = np.linspace(0, 1, 800)
r = np.clip(1.5 - np.abs(4 * t - 3), 0, 1); g = np.clip(1.5 - np.abs(4 * t - 2), 0, 1); bl = np.clip(1.5 - np.abs(4 * t - 1), 0, 1)
for i in range(800): ImageDraw.Draw(bar).line([(50 + i, 5), (50 + i, 40)], fill=(int(r[i] * 255), int(g[i] * 255), int(bl[i] * 255)))
d = ImageDraw.Draw(bar); d.text((20, 48), f'{lo:.2f} m', fill='black', font=font(34)); d.text((760, 48), f'{hi:.2f} m', fill='black', font=font(34)); d.text((330, 48), '높이(지도 좌표 z)', fill='black', font=font(34))
side = Image.open(R3 / 'side_x_height.png').convert('RGB')
top = labeled(img, '(가) 위에서 본 높이색(5~99.5 백분위 구간을 색으로 표시)'); top.paste(bar, (top.width - 960, 120))
stack([top, labeled(side, '(나) 옆면 정사영(높이색)')]).save(out / 'F12_height.png')
# 4) Pose graph + loop closure + 궤적
img = Image.open(R3 / 'top_height_posegraph.png').convert('RGB'); scalebar(img, 150.0)
band = Image.new('RGB', (img.width, 250), 'white'); d = ImageDraw.Draw(band); x0, y0 = 40, 15
d.line([(x0, y0 + 30), (x0 + 120, y0 + 30)], fill='black', width=10); d.text((x0 + 150, y0 + 6), '최적화 자세 752개를 노드 번호 순으로 이은 궤적', fill='black', font=font(40))
d.ellipse([x0 + 50, y0 + 90, x0 + 74, y0 + 114], fill=(0, 90, 255)); d.text((x0 + 150, y0 + 72), '궤적 노드(6개마다 표시)', fill='black', font=font(40))
d.line([(x0 + 1150, y0 + 30), (x0 + 1270, y0 + 30)], fill=(255, 0, 255), width=10); d.text((x0 + 1300, y0 + 6), '전역 루프 폐합 83쌍(방향 무시 유일 쌍)', fill='black', font=font(40))
d.text((x0 + 1150, y0 + 72), '배경 색: 높이(그림 12와 같음). 근접 링크 1,186쌍은 그리지 않음', fill='black', font=font(36))
d.text((x0, y0 + 150), '이 궤적은 RTAB-Map이 최적화한 자세이며 독립 장비로 잰 실측 궤적이 아니다.', fill='black', font=font(36))
labeled(stack([band, img]), 'Pose Graph, 루프 폐합, 주행 궤적(RTAB-Map 최적화 결과)').save(out / 'F13_posegraph.png')
# 5) 센서 대표: 평균 주기 + RGB-D 시각 차 CDF
def topics(p):
    import csv
    return {r['topic']: r for r in csv.DictReader(open(p, encoding='utf-8'))}
Th, Tm = topics(base / 'runs/sensors_H107_r3/topics.csv'), topics(base / 'runs/sensors_MC1F_r1/topics.csv')
names = ['/scan', '/imu', '/odom', '/odometry/filtered', '/rec/rgb/compressed', '/rec/depth/compressed', '/camera/depth/camera_info']
C1, C2 = '#1f77b4', '#ff7f0e'
fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.8), gridspec_kw={'width_ratios': [1.2, 1]})
xx = np.arange(len(names)); ax[0].bar(xx - 0.2, [float(Th[n]['rate_hz']) for n in names], 0.4, color=C1, label='H107 수동 주행(12-05, 1,217 s)'); ax[0].bar(xx + 0.2, [float(Tm[n]['rate_hz']) for n in names], 0.4, color=C2, label='MC관 1층 자동 맵핑(12-06, 2,758 s)')
for i, n in enumerate(names): ax[0].text(i - 0.2, float(Th[n]['rate_hz']) * 1.08, f"{float(Th[n]['rate_hz']):.1f}", ha='center', fontsize=8.5); ax[0].text(i + 0.2, float(Tm[n]['rate_hz']) * 1.08, f"{float(Tm[n]['rate_hz']):.1f}", ha='center', fontsize=8.5)
ax[0].set_yscale('log'); ax[0].set_ylim(2, 300); ax[0].set_xticks(xx); ax[0].set_xticklabels([n.replace('/compressed', '').replace('/camera/depth/', '') for n in names], rotation=35, ha='right', fontsize=9)
ax[0].set_ylabel('평균 수신 주기 (Hz, 로그 축)'); ax[0].set_title('토픽별 기록 주기'); ax[0].legend(fontsize=8.5, loc='upper right'); ax[0].grid(axis='y', alpha=.3)
for lab, p, c in (('H107 수동', 'runs/sensors_H107_r3/rgbd_diff.csv', C1), ('MC 1층 자동', 'runs/sensors_MC1F_r1/rgbd_diff.csv', C2)):
    v = np.abs(np.genfromtxt(base / p, skip_header=1)) * 1000; v.sort(); ax[1].plot(v, np.arange(1, len(v) + 1) / len(v), color=c, lw=2, label=f'{lab} (n={len(v):,}, 중앙값 {np.median(v):.2f} ms, p95 {np.percentile(v, 95):.1f} ms)')
ax[1].set_xlabel('|가장 가까운 깊이 헤더 시각 − RGB 헤더 시각| (ms)'); ax[1].set_ylabel('누적 비율'); ax[1].set_title('RGB-깊이 헤더 시각 차(노출 시각 아님)', fontsize=11); ax[1].legend(fontsize=8.5, loc='lower right'); ax[1].grid(alpha=.3); ax[1].set_xlim(0, 20.5)
fig.tight_layout(); fig.savefig(out / 'F14_sensor_rates_rgbd.png', dpi=200); plt.close(fig)
# 6) 이동·정지 시간 + 표 대신 막대
M = json.load(open(base / 'runs/motion_r1/motion_summary.json')); fig, ax = plt.subplots(figsize=(6.4, 3.2))
keys = list(M); mv = [M[k]['moving_time_s'] for k in keys]; st = [M[k]['still_time_s'] for k in keys]
ax.barh(keys, mv, color=C1, label='이동(|vx|>0.02 m/s 또는 |ωz|>0.05 rad/s, 바퀴 주행계)'); ax.barh(keys, st, left=mv, color='#bbbbbb', label='정지')
for i, k in enumerate(keys): ax.text(mv[i] / 2, i, f"{mv[i]:.0f} s ({M[k]['moving_frac']*100:.1f}%)", ha='center', va='center', color='white', fontsize=9); ax.text(mv[i] + st[i] / 2, i, f"{st[i]:.0f} s", ha='center', va='center', fontsize=9)
ax.set_xlabel('기록 시간 (s)'); ax.legend(fontsize=7.5, loc='lower right'); ax.set_title('기록 안의 이동·정지 시간(임무가 달라 우열 비교 아님)', fontsize=10); fig.tight_layout(); fig.savefig(out / 'F15_motion_time.png', dpi=200); plt.close(fig)
# 7) 바퀴 주행계 대 EKF(S5 재구성, 글자 크기 확대)
def ld(pth): return np.genfromtxt(pth, delimiter=',', names=True)
fig = plt.figure(figsize=(9.5, 6.4)); gs = fig.add_gridspec(2, 2, height_ratios=[1.25, 1]); a0 = fig.add_subplot(gs[0, :]); a1 = fig.add_subplot(gs[1, 0]); a2 = fig.add_subplot(gs[1, 1])
for k, (nm, d) in enumerate((('H107 수동(12/5)', 'runs/sensors_H107_r3'), ('MC관 1층 자동(12/6)', 'runs/sensors_MC1F_r1'))):
    a = ld(base / d / 'odom_vs_ekf.csv'); c = (C1, C2)[k]
    a0.scatter(a['odom_vx'], a['ekf_vx'], s=2, alpha=.25, color=c, label=nm)
    a1.hist(a['ekf_wz'] - a['odom_wz'], bins=100, alpha=.6, color=c, range=(-0.3, 0.3), label=f"{nm.split('(')[0]} 평균 {np.mean(a['ekf_wz'] - a['odom_wz']):.3f}")
    d_ = np.hypot(np.diff(a['odom_x']), np.diff(a['odom_y'])).sum(); e_ = np.hypot(np.diff(a['ekf_x']), np.diff(a['ekf_y'])).sum()
    a2.bar([k * 2, k * 2 + 1], [d_, e_], color=[c, 'gray']); a2.text(k * 2, d_, f'{d_:.0f}', ha='center', va='bottom'); a2.text(k * 2 + 1, e_, f'{e_:.0f}', ha='center', va='bottom')
a0.set_xlabel('바퀴 주행계 선속도 vx (m/s)'); a0.set_ylabel('EKF 선속도 vx (m/s)'); a0.set_title('선속도 비교(시간 보간)'); a0.legend(fontsize=9, markerscale=4); a0.grid(alpha=.3)
a1.set_xlabel('EKF ωz − 바퀴 ωz (rad/s)'); a1.set_ylabel('표본 수'); a1.set_title('각속도 차 분포'); a1.legend(fontsize=8.5)
a2.set_xticks([0, 1, 2, 3]); a2.set_xticklabels(['H107\n바퀴', 'H107\nEKF', 'MC관\n바퀴', 'MC관\nEKF']); a2.set_ylim(0, 170); a2.set_ylabel('누적 평면 이동량 (m)'); a2.set_title('누적 이동량(5배 솎음, 추정)')
fig.tight_layout(); fig.savefig(out / 'F16_wheel_ekf.png', dpi=200); plt.close(fig)
print(sorted(p.name for p in out.glob('*.png')))
