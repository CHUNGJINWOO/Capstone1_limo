"""[d45] 학습 곡선과 학습 전후 경로 비교 그림(오프라인). 사용: python3 -s render_compare.py <출력 폴더>

평면도: 로봇 원점, 위 = 전방(+x), 왼쪽 = 로봇 왼쪽(+y). 점 번호는 이동 단계이며 시간이 아니다.
오프라인 결과이며 충돌 판정·주행 검증이 아니다.
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image

EXP = Path(__file__).resolve().parents[1]
D44 = EXP.parent / 'd44_alpamayo_20261205_A7r1' / 'scripts'
LOCAL = EXP.parents[1] / 'local_data'
sys.path.insert(0, str(D44))
import analyze as A  # noqa: E402

font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').get_name()
plt.rcParams['axes.unicode_minus'] = False
# 검증한 4색(색각 이상 구분 통과). 색 외에 marker 모양을 함께 쓴다.
STYLE = {'B0': ('#2a78d6', 'o', 'B0 원본'), 'P': ('#eb6834', 's', 'P 공개(TartanGround)'), 'S': ('#1baf7a', '^', 'S Gazebo'), 'PS': ('#4a3aa7', 'D', 'PS 결합')}
SCENES = ['s1_lobby_c0', 's3_window_brick_c0', 's4_window_near_c0', 's5_pillar_close_c0', 's6_stall_c0', 'e2_to_doors_stall_stall_now']


def curves(out):
    panels = [('P: 공개 학습 (검증 Supermarket)', [('pilot_lr3e-4', 'lr 3e-4', '#eb6834', '-'), ('pilot_lr1e-3', 'lr 1e-3', '#2a78d6', '--')]),
              ('S: Gazebo 학습 (검증 rec2)', [('arm_gz', 'lr 3e-4', '#1baf7a', '-')]),
              ('PS: 결합 학습 (검증 두 묶음)', [('arm_ps', 'lr 3e-4', '#4a3aa7', '-')])]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2), dpi=130)
    for ax, (title, runs) in zip(axes, panels):
        for run, label, color, ls in runs:
            rows = [json.loads(x) for x in (EXP / 'runs' / run / 'log.jsonl').read_text().splitlines()]
            ev = [r for r in rows if r['kind'] == 'eval']
            ax.plot([r['step'] for r in ev], [r['val_loss'] for r in ev], color=color, ls=ls, lw=2, label=f'검증 {label}')
            ax.plot([r['step'] for r in ev], [r['train_probe_loss'] for r in ev], color=color, ls=':', lw=1.2, label=f'학습 표본 {label}')
        ax.set_yscale('log'); ax.set_title(title, fontsize=11); ax.set_xlabel('optimizer update'); ax.set_ylabel('flow loss (고정 t·noise, 로그 축)')
        ax.grid(color='#e1e0d9', lw=0.7); ax.legend(fontsize=8)
    fig.text(0.01, 0.005, '검증 묶음이 서로 달라 패널 사이의 손실 크기는 비교할 수 없음. 손실 감소는 주행 성능 향상의 증거가 아님.', fontsize=9, color='#a33')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(out / 'loss_curves.png'); plt.close(fig)


def limo(out):
    results = [json.loads(x) for x in (EXP / 'runs' / 'eval_main.jsonl').read_text().splitlines()]
    pred = {(r['model'], r['id'], r['seed']): r for r in results if r['kind'] == 'predict' and r['set'].startswith('limo')}
    jobs = {}
    for f in ('jobs_single', 'jobs_episode'):
        for j in json.loads((LOCAL / 'd44_alpamayo_A7r1' / 'limo' / f'{f}.json').read_text())['jobs']:
            jobs[j['id']] = j
    bag = A.Bag(LOCAL / 'd44_alpamayo_A7r1' / 'limo' / 'bag_extract2.json')
    scenes = [s for s in SCENES if s in jobs]
    fig, axes = plt.subplots(len(scenes), 3, figsize=(15, 3.7 * len(scenes)), dpi=100, gridspec_kw={'width_ratios': [1.7, 1, 1]})
    for row, sid in zip(axes, scenes):
        job = jobs[sid]
        row[0].imshow(Image.open(job['frames'][-1])); row[0].axis('off')
        row[0].set_title(f'{sid}  "{job["goal"]}"', fontsize=9)
        scan, _ = bag.scan_points(job['meta']['t_obs']['wall_epoch'])
        seeds = sorted(s for m, i, s in pred if m == 'B0' and i == sid)
        paths = [pred[(m, sid, s)]['waypoints'] for m in STYLE for s in seeds]
        half = max(1.2, 1.2 * max(math.hypot(p[0], p[1]) for w in paths for p in w))
        for ax, group in zip(row[1:], (['B0', 'P'], ['S', 'PS'])):
            if scan:
                ax.scatter([p[1] for p in scan], [p[0] for p in scan], s=4, c='#9a9a96', label='LiDAR')
            ax.add_patch(plt.Circle((0, 0), A.RADIUS, fill=False, ls=':', color='#555'))
            for m in ['B0'] + [g for g in group if g != 'B0']:
                color, marker, label = STYLE[m]
                for s in seeds:
                    w = pred[(m, sid, s)]['waypoints']
                    ax.plot([0] + [p[1] for p in w], [0] + [p[0] for p in w], color=color, marker=marker, ms=3.5 if s == seeds[0] else 0,
                            lw=2 if s == seeds[0] else 0.8, alpha=1 if s == seeds[0] else 0.5, label=label if s == seeds[0] else None)
            ax.set_xlim(half, -half); ax.set_ylim(-0.4 * half, 1.6 * half); ax.set_aspect('equal'); ax.grid(color='#e1e0d9', lw=0.6)
            ax.legend(fontsize=7, loc='upper left')
    fig.text(0.01, 0.002, '실제 LIMO 12-04 녹화에 대한 오프라인 추론(굵은 선 seed 0, 가는 선 다른 seed). 정답 경로 없음 · 충돌/주행 판정 아님 · 영상의 사람 포함 여부 확인 전 외부 게시 금지.', fontsize=9, color='#a33')
    fig.tight_layout(rect=(0, 0.015, 1, 1))
    fig.savefig(out / 'limo_before_after.png'); plt.close(fig)


if __name__ == '__main__':
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    curves(out)
    if len(sys.argv) < 3:
        limo(out)
