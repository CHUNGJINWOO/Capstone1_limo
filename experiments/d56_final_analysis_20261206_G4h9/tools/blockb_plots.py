#!/usr/bin/env python3
"""[d56] 블록 B 구간 그래프. 입력: blockb_extract 의 CSV 폴더와 d53 검사기 episodes.jsonl. 출력: PNG+SVG.
학습 메모: 속도 사슬(/cmd_vel_nav→smoothed→cm→checked)과 바퀴 odom·EKF 선속도, 자이로 yaw rate 를 같은 시간축에 둔다.
세로선: 목표 명령(green), 정지 명령(red), Nav2 action 상태 전환(회색 점선, 4=SUCCEEDED 5=CANCELED 6=ABORTED), 검사기가 판정한 정지 시각(검정).
측정되지 않은 값은 그리지 않는다. 시각은 LIMO 시계. (evo_venv 의 python 으로 실행)
사용: blockb_plots.py <csv 폴더> <episodes.jsonl> <새 출력 폴더>"""
import sys, json
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
csvd, epf, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]); out.mkdir(parents=True)
def load(n):
    f = csvd / n
    return np.genfromtxt(f, delimiter=',', names=True, dtype=None, encoding='utf-8')
odom, ekf, imu = load('odom.csv'), load('odometry_filtered.csv'), load('imu.csv')
cmds = {k: load(f'cmd_vel_{k}.csv') for k in ('nav', 'smoothed', 'cm', 'checked')}
st = load('navigate_to_pose__action_status.csv')
eps = {json.loads(l)['episode']: json.loads(l) for l in open(epf)}
def trans(w0, w1):
    prev, res = None, []
    for r in st:
        if not (w0 <= r['recv_t'] <= w1): continue
        s = str(r['status_list'])
        if s != prev: res.append((float(r['recv_t']), s)); prev = s
    return res
def one(ep, pad=3.0):
    e = eps[ep]; w0, w1 = e['limo_window']; t0 = w0 - pad; t1 = w1 + pad
    fig, ax = plt.subplots(4, 1, figsize=(10, 8.5), sharex=True)
    def sel(a, k='recv_t'): m = (a[k] >= t0) & (a[k] <= t1); return a[m]
    for nm, a in cmds.items():
        s = sel(a); ax[0].plot(s['recv_t'] - w0, s['linear_x'], lw=1, label=f'cmd_vel_{nm}')
    ax[0].set_ylabel('명령 선속도 (m/s)'); ax[0].legend(fontsize=7, ncol=4, loc='upper right')
    for nm, a in (('wheel odom', odom), ('EKF', ekf)):
        s = sel(a); ax[1].plot(s['recv_t'] - w0, s['vx'], lw=1, label=nm)
    ax[1].set_ylabel('측정 선속도 (m/s)'); ax[1].legend(fontsize=7)
    for nm, a, k in (('wheel odom wz', odom, 'wz'), ('EKF wz', ekf, 'wz'), ('IMU gz', imu, 'gz')):
        s = sel(a); ax[2].plot(s['recv_t'] - w0, s[k], lw=0.8, label=nm)
    ax[2].set_ylabel('각속도 (rad/s)'); ax[2].legend(fontsize=7, ncol=3)
    sp = np.hypot(np.diff(odom['x']), np.diff(odom['y'])) / np.maximum(np.diff(odom['recv_t']), 1e-3)
    s = sel(odom); ax[3].plot(s['recv_t'] - w0, np.abs(s['vx']), lw=1, color='k', label='|wheel vx|'); ax[3].axhline(0.02, color='orange', ls='--', lw=0.8, label='정지 문턱 0.02'); ax[3].set_ylabel('|vx| (m/s)'); ax[3].legend(fontsize=7)
    ax[3].set_xlabel(f'시간 (s, {ep} 시작 기준)')
    for c in e.get('commands', []):
        col = 'tab:red' if c['type'] == 'stop' else 'tab:green'
        for a in ax: a.axvline(c['t_limo'] - w0, color=col, lw=1)
        ax[0].text(c['t_limo'] - w0, ax[0].get_ylim()[1], c['type'], color=col, fontsize=7, va='top')
    for sc in e.get('stop_commands', []):
        ts = sc['t_limo'] + sc['stop_latency_s']
        for a in ax: a.axvline(ts - w0, color='k', lw=1.2)
    for t, s_ in trans(t0, t1):
        for a in ax: a.axvline(t - w0, color='gray', ls=':', lw=0.8)
        ax[3].text(t - w0, 0.01, s_.split(';')[-1], fontsize=6, rotation=90, color='gray')
    for a in ax: a.axvspan(0, w1 - w0, color='yellow', alpha=0.06); a.grid(alpha=0.3)
    ax[0].set_title(f"{ep} {e['behavior_name']} — 검사기 {e['quality']}  (노란 띠 = 검사 구간)", fontsize=10)
    fig.tight_layout(); fig.savefig(out / f'{ep}.png', dpi=170); fig.savefig(out / f'{ep}.svg'); plt.close(fig)
for ep in ['E01','E02','E03','E04','E05','E06','E08','E10','E11','E13']: one(ep)
# 6개 정지 명령 한 장 요약(명령 시각을 0 으로 맞춘 선속도)
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
lat = []
for ep in ['E01','E02','E03','E04','E05','E06']:
    e = eps[ep]; c = [x for x in e['commands'] if x['type'] == 'stop'][0]; t = c['t_limo']
    for a, key in ((odom, 'vx'),):
        m = (a['recv_t'] >= t - 2) & (a['recv_t'] <= t + 4); ax[0].plot(a['recv_t'][m] - t, a[key][m], lw=1, label=ep)
    lat.append(e['stop_commands'][0]['stop_latency_s'])
ax[0].axvline(0, color='r'); ax[0].set_xlabel('정지 명령 기준 시간 (s)'); ax[0].set_ylabel('wheel odom 선속도 (m/s)'); ax[0].legend(fontsize=7, ncol=3); ax[0].grid(alpha=.3); ax[0].set_title('정지 명령 6회: 명령 전후 선속도')
ax[1].bar(['E01','E02','E03','E04','E05','E06'], lat, color='tab:blue'); ax[1].set_ylabel('검사기 정지 지연 (s)'); ax[1].set_title('명령 → 정지 판정 지연(odom_only)'); ax[1].grid(axis='y', alpha=.3)
for i, v in enumerate(lat): ax[1].text(i, v, f'{v:.2f}', ha='center', va='bottom', fontsize=8)
fig.tight_layout(); fig.savefig(out / 'stop6_summary.png', dpi=170); fig.savefig(out / 'stop6_summary.svg')
