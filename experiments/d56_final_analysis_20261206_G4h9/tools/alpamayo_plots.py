#!/usr/bin/env python3
"""[d56] Alpamayo B0·Adapter 비교 그래프. 값은 Claude-06 의 기존 보고서 표에서 옮겼다(읽기 전용 재사용, 재계산 없음).
출처: d45 DETAIL_REPORT.md §11~12 (공개 P1001·P1000, Gazebo rec2, LIMO 12-04 장면), d48 phase6h REPORT_N1.md §4 (LIMO 12-05 L43/L44/L45, 조건 A0·F25·B15).
원칙: 평가 조건이 다른 값은 같은 축에 섞지 않는다 → 조건별로 패널을 나눈다. 옮겨 적은 값은 alpamayo_values.csv 로 같이 저장한다(손으로 옮김 = 전사 오류 가능, 원문 대조 필요).
evo_venv python 으로 실행. 사용: alpamayo_plots.py <새 출력 폴더>"""
import sys, csv
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
out = Path(sys.argv[1]); out.mkdir(parents=True)
COL = {'B0': 'tab:gray', 'P': 'tab:blue', 'S': 'tab:green', 'PS': 'tab:purple', 'L43': 'tab:red', 'L44': 'tab:orange', 'L45': 'goldenrod'}
V = []   # (조건, 지표, 모델, 값, 출처)
def add(cond, metric, d, src):
    for k, v in d.items(): V.append((cond, metric, k, v, src))
s11 = 'd45 DETAIL_REPORT §11'; s12 = 'd45 DETAIL_REPORT §12'; sn = 'd48 REPORT_N1 §4'
add('공개 평가 P1001', 'ADE m', dict(B0=.448, P=.422, S=.357, PS=.375), s11); add('공개 평가 P1001', 'FDE m', dict(B0=.873, P=.726, S=.666, PS=.654), s11)
add('공개 평가 P1001', '끝 yaw 오차 °', dict(B0=20.5, P=28.4, S=32.2, PS=28.6), s11); add('공개 평가 P1001', '명령 일치 /198', dict(B0=168, P=177, S=167, PS=175), s11)
add('공개 평가 P1001', 'seed 산포 m', dict(B0=.080, P=.384, S=.171, PS=.404), s11)
add('공개 검증 P1000', 'ADE m', dict(B0=.440, P=.367, S=.367, PS=.332), s11); add('공개 검증 P1000', '끝 yaw 오차 °', dict(B0=22.7, P=29.7, S=31.9, PS=28.8), s11); add('공개 검증 P1000', '명령 일치 /162', dict(B0=148, P=139, S=136, PS=136), s11)
add('Gazebo 검증 rec2', 'ADE m', dict(B0=.276, P=.338, S=.144, PS=.253), s11); add('Gazebo 검증 rec2', '명령 일치 /324', dict(B0=311, P=280, S=303, PS=303), s11)
add('LIMO 12-05 val_manual(A0, 114)', 'ADE m', dict(B0=.408, L43=.226, L44=.219, L45=.215), sn); add('LIMO 12-05 val_manual(A0, 114)', 'FDE m', dict(B0=.706, L43=.413, L44=.399, L45=.387), sn)
add('LIMO 12-05 val_manual(A0, 114)', '끝 yaw 오차 °', dict(B0=17.7, L43=23.4, L44=22.2, L45=21.2), sn)
add('LIMO 12-05 val_uvc(A0, 36)', 'ADE m', dict(B0=.263, L43=.254, L44=.250, L45=.241), sn); add('LIMO 12-05 val_uvc(A0, 36)', '끝 yaw 오차 °', dict(B0=30.6, L43=36.7, L44=35.1, L45=34.9), sn)
add('LIMO 12-05 정지 명령 F25(/108)', '정지 판정 수', dict(B0=31, L43=5, L44=5, L45=5), sn); add('LIMO 12-05 정지 명령 B15(/108)', '정지 판정 수', dict(B0=36, L43=11, L44=11, L45=12), sn)
add('LIMO 12-05 장면 F25', '충돌 후보 거부 /144', dict(B0=40, L43=21, L44=24, L45=21), sn); add('LIMO 12-05 장면 F25', '관측 부족 거부', dict(B0=38, L43=61, L44=56, L45=53), sn)
add('LIMO 12-05 val loss(val_merged 150)', 'val loss step 1000', dict(L43=.305, L44=.316, L45=.305), sn); add('LIMO 12-05 val loss(val_merged 150)', 'val loss step 0 (B0)', dict(B0=1.096), sn)
add('LIMO 12-04 장면 s6_stall_c3 "Stop." (5 seed)', '정지 출력 수 /5', dict(B0=4, P=0, S=1, PS=2), s12); add('LIMO 12-04 장면 s6_stall_c3 "Stop." (5 seed)', '근접 출력 수 /5', dict(B0=0, P=2, S=2, PS=2), s12)
add('LIMO 12-04 좌·우 명령(25출력)', '방향 일치', dict(B0=18, P=14, S=13, PS=11), s12)
with open(out / 'alpamayo_values.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['condition', 'metric', 'model', 'value', 'source']); w.writerows(V)
conds = []
for c, *_ in V:
    if c not in conds: conds.append(c)
def panel(cond, metrics, nm, w=3.2):
    fig, ax = plt.subplots(1, len(metrics), figsize=(w * len(metrics), 3.6)); ax = np.atleast_1d(ax)
    for a, m in zip(ax, metrics):
        rows = [(k, v) for c, mm, k, v, _ in V if c == cond and mm == m]
        a.bar([k for k, _ in rows], [v for _, v in rows], color=[COL[k] for k, _ in rows])
        for i, (k, v) in enumerate(rows): a.text(i, v, f'{v:g}', ha='center', va='bottom', fontsize=7)
        a.set_title(m, fontsize=9); a.grid(axis='y', alpha=.3)
    fig.suptitle(cond, fontsize=10); fig.tight_layout(); fig.savefig(out / f'{nm}.png', dpi=170); fig.savefig(out / f'{nm}.svg'); plt.close(fig)
panel('공개 평가 P1001', ['ADE m', 'FDE m', '끝 yaw 오차 °', '명령 일치 /198', 'seed 산포 m'], 'A1_public_P1001', 2.6)
panel('공개 검증 P1000', ['ADE m', '끝 yaw 오차 °', '명령 일치 /162'], 'A2_public_P1000')
panel('Gazebo 검증 rec2', ['ADE m', '명령 일치 /324'], 'A3_gazebo_rec2')
panel('LIMO 12-05 val_manual(A0, 114)', ['ADE m', 'FDE m', '끝 yaw 오차 °'], 'A4_limo1205_val_manual')
panel('LIMO 12-05 val_uvc(A0, 36)', ['ADE m', '끝 yaw 오차 °'], 'A5_limo1205_val_uvc')
fig, ax = plt.subplots(1, 3, figsize=(10.5, 3.6))
for a, (cond, m) in zip(ax, [('LIMO 12-05 정지 명령 F25(/108)', '정지 판정 수'), ('LIMO 12-05 정지 명령 B15(/108)', '정지 판정 수'), ('LIMO 12-05 장면 F25', '충돌 후보 거부 /144')]):
    rows = [(k, v) for c, mm, k, v, _ in V if c == cond and mm == m]; a.bar([k for k, _ in rows], [v for _, v in rows], color=[COL[k] for k, _ in rows])
    for i, (k, v) in enumerate(rows): a.text(i, v, f'{v:g}', ha='center', va='bottom', fontsize=8)
    a.set_title(cond + '\n' + m, fontsize=8); a.grid(axis='y', alpha=.3)
fig.tight_layout(); fig.savefig(out / 'A6_limo1205_stop_collision.png', dpi=170); fig.savefig(out / 'A6_limo1205_stop_collision.svg'); plt.close(fig)
panel('LIMO 12-04 장면 s6_stall_c3 "Stop." (5 seed)', ['정지 출력 수 /5', '근접 출력 수 /5'], 'A7_limo1204_stop_scene')
print(len(V), 'values')
