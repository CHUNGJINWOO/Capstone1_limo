#!/usr/bin/env python3
"""[d49] 보고용 그림 2장: (1) 실차 단차 접근의 깊이 고도 단면 (2) 방법별 합성 위험 검출·실차 오름 차단.

사용: /usr/bin/python3 -s -B figures.py <출력 폴더>
"""
import datetime
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
sys.path.insert(0, str(HERE / 'tools'))
import data as D  # noqa: E402
import eval_traversability as E  # noqa: E402

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
font_manager.fontManager.addfont(FONT)
plt.rcParams.update({'font.family': font_manager.FontProperties(fname=FONT).get_name(), 'axes.unicode_minus': False,
                     'axes.spines.top': False, 'axes.spines.right': False, 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb'})


def profile(out):
    rec = D.Recording('manual9')
    fig, ax = plt.subplots(figsize=(8.4, 4.2))
    cases = (('20:59:39', -1.0, '#2a78d6', '오름 ① (20:59)'), ('21:11:07', -1.0, '#eb6834', '오름 ② (21:11)'),
             ('21:05:31', 1.0, '#1baf7a', '내림 (21:05)'))
    for when, sign, color, label in cases:
        t0 = datetime.datetime.strptime('2026-12-05 ' + when, '%Y-%m-%d %H:%M:%S').timestamp()
        ts = np.arange(t0 - 2.0, t0 + 6.0, 0.02)
        onset = float(ts[np.argmax(rec.tilt_deg(ts)[0] * sign > 1.8)])
        m = E.build(rec, onset - 2.0)
        med = m.layer('med')
        xs = m.x0 + (np.arange(m.nx) + 0.5) * m.cell
        cols = np.abs(-m.y1 + (np.arange(m.ny) + 0.5) * m.cell) <= 0.11
        h = np.array([np.nan if np.isnan(r).all() else np.nanmedian(r) for r in med[:, cols]]) * 1000
        keep = xs <= 1.35
        ax.plot(xs[keep], h[keep], color=color, lw=2, label=label)
    for y, text in ((25, '깊이 장애물 기준 +25 mm'), (-25, None)):
        ax.axhline(y, color='#52514e', lw=1, ls=(0, (4, 3)))
        if text:
            ax.text(0.01, y + 1.5, text, color='#52514e', fontsize=9)
    ax.axhline(0, color='#c3c2b7', lw=0.8)
    ax.set_ylim(-32, 42)
    ax.set_xlabel('기울기가 시작되기 2 s 전 위치에서 앞쪽 거리 [m]')
    ax.set_ylabel('바닥 높이 [mm]')
    ax.set_title('수동 주행이 실제로 넘은 높이 변화를 깊이 카메라로 본 단면 (참값 측량 아님)', fontsize=11, loc='left')
    ax.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(out / 'real_step_profile.png', dpi=130)


def heatmap(out):
    r = json.loads((HERE / 'runs/eval_methods_r1.json').read_text())
    climb = json.loads((HERE / 'runs/eval_real_climb.json').read_text())
    names = ['fixed', 'fixed_imu', 'near_plane', 'line', 'cell_step', 'd20_r3']
    head = ['고정 2.5 cm\n(배포 방식)', '고정+IMU', '근거리 평면', '선 추적', '칸 단차', '12-01 분석기']
    rows = [('box2', '상자 2 cm'), ('box3', '상자 3 cm'), ('box5', '상자 5 cm'), ('sill24', '문턱 2.4 cm'), ('stepup24', '턱 오름 2.4 cm'),
            ('cable5', '선 5 mm'), ('cable10', '선 10 mm'), ('drop5', '낙차 5 cm'), ('drop15', '낙차 15 cm')]
    value = np.zeros((len(rows) + 2, len(names)))
    for i, (kind, _) in enumerate(rows):
        for j, n in enumerate(names):
            total = hit = 0
            for rec in r['recordings'].values():
                for dist in (0.6, 0.9):
                    s = rec['injected'].get(f'{kind}@{dist}/pessimistic/{n}')
                    if s:
                        total, hit = total + s[0], hit + s[1]
            value[i, j] = 100 * hit / total
    for j, n in enumerate(names):
        value[-2, j] = 100 * sum(v[n]['blocked_frames'] for v in climb.values()) / sum(v[n]['frames'] for v in climb.values())
        clean = [v['clean_corridor'][n] for v in r['recordings'].values()]
        value[-1, j] = sum(c['false_block_frame_pct'] * c['frames'] for c in clean) / sum(c['frames'] for c in clean)
    labels = [t for _, t in rows] + ['실차 오름을 막음', '실제 통과 평지 오차단']
    cmap = LinearSegmentedColormap.from_list('blue', ['#fcfcfb', '#cde2fb', '#5598e7', '#104281'])
    fig, ax = plt.subplots(figsize=(9.2, 5.6))
    ax.imshow(value, cmap=cmap, vmin=0, vmax=100, aspect='auto')
    for i in range(value.shape[0]):
        for j in range(value.shape[1]):
            ax.text(j, i, f'{value[i, j]:.0f}', ha='center', va='center', fontsize=10, color='#ffffff' if value[i, j] > 60 else '#0b0b0b')
    ax.set_xticks(range(len(names)), head, fontsize=9)
    ax.xaxis.tick_top()
    ax.set_yticks(range(len(labels)), labels, fontsize=10)
    ax.axhline(len(rows) - 0.5, color='#fcfcfb', lw=6)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    fig.text(0.01, 0.015, '위 9행: 실차 장면에 합성한 위험의 검출률 %(거리 0.6·0.9 m, 원래 무효 화소는 무효 유지). 클수록 좋음.\n'
             '아래 2행: 실제 기록. 작을수록 덜 막음 — 단, 막지 않음이 안전하다는 뜻은 아니다.', fontsize=9, color='#52514e')
    fig.tight_layout(rect=(0, 0.075, 1, 1))
    fig.savefig(out / 'method_comparison.png', dpi=130)


if __name__ == '__main__':
    target = Path(sys.argv[1])
    target.mkdir(parents=True, exist_ok=True)
    profile(target)
    heatmap(target)
