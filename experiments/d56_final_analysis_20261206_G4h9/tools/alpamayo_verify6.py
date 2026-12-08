#!/usr/bin/env python3
"""[d56] 보고서에 새로 쓰는 Phase 6f~6h 수치를 원본 기록(JSON)과 대조한다. 읽기 전용, 결과 CSV 만 쓴다.

학습 메모
  * 6f 동치성 원본: local_data/d48_alpamayo_scale_M7s3/phase6f/gpu_bf16/result.json
  * 6g 이력 간격 원본: phase6g/runs/analysis3/{summary_hist,nl_summary}.json
  * 6h seed 재현 원본: phase6h/runs/analysis_r2/summary_n1.json
  * 보고서 표기(소수 3자리 등)에 맞춰 반올림해 비교한다. 못 찾는 항목은 MISSING 으로 남긴다(통과로 세지 않는다).
사용: alpamayo_verify6.py <저장소 루트> <새 출력 csv>
"""
import sys, json, csv
from pathlib import Path
root, out = Path(sys.argv[1]), Path(sys.argv[2])
assert not out.exists()
D = root / 'experiments/d48_alpamayo_scale_20261206_M7s3'
h6 = json.load(open(D / 'phase6h/runs/analysis_r2/summary_n1.json'))
g6 = json.load(open(D / 'phase6g/runs/analysis3/summary_hist.json'))
nl = json.load(open(D / 'phase6g/runs/analysis3/nl_summary.json'))
f6 = json.load(open(root / 'local_data/d48_alpamayo_scale_M7s3/phase6f/gpu_bf16/result.json'))
sc = json.load(open(D / 'phase6h/runs/analysis_r2/scene_summary.json'))
rows = []
def chk(name, cited, raw, tol=None):
    if raw is None: rows.append((name, cited, 'MISSING', 'MISSING')); return
    if isinstance(cited, str): ok = str(raw) == cited
    else: ok = abs(float(raw) - cited) <= (tol if tol is not None else 0.0005 + 1e-9)
    rows.append((name, cited, raw, 'MATCH' if ok else 'MISMATCH'))
# 6h: 정답 있는 집합 A0|val_manual
for m, c in {'B0': (.408, .706, 17.7, 290), 'L43': (.226, .413, 23.4, 292), 'L44': (.219, .399, 22.2, 300), 'L45': (.215, .387, 21.2, 307)}.items():
    r = h6['gt']['A0|val_manual']['models'][m]
    chk(f'6h A0 val_manual {m} ADE', c[0], r['ade']); chk(f'6h {m} FDE', c[1], r['fde']); chk(f'6h {m} end_yaw', c[2], r['end_yaw'], 0.05); chk(f'6h {m} cmd_match', str(c[3]), r['command_match'][0])
for m, c in {'L44': (-0.189, 4.5), 'L45': (-0.193, 3.6)}.items():
    r = h6['gt']['A0|val_manual']['L_minus_B0'][m]
    chk(f'6h L-B0 ADE {m}', c[0], r['ade']['mean']); chk(f'6h L-B0 yaw {m}', c[1], r['end_yaw']['mean'], 0.05)
# 6h: 정지 명령(장면 12 x 명령 3 x seed 3 = 108)
for cond, cited in {'F25': (31, 5, 5, 5), 'B15': (36, 11, 11, 12)}.items():
    for m, c in zip(('B0', 'L43', 'L44', 'L45'), cited):
        chk(f'6h stop {cond} {m}', str(c), h6['stop'][cond][m]['stop'][0])
# 6h: val loss, 학습 완료 상태
for m, c in {'L43': .305, 'L44': .316, 'L45': .305}.items():
    v = h6['train'][m]['val_loss']; chk(f'6h val_loss step1000 {m}', c, v.get('1000'))
for m in ('L44', 'L45'): rows.append((f'6h {m} train end', 'COMPLETED', h6['train'][m]['ends'][0], 'MATCH' if h6['train'][m]['ends'][0] == 'COMPLETED' else 'MISMATCH'))
# 6h: 장면 충돌 후보 거부(F25, /144) — 그림 17 오른쪽 아래
for m, c in {'B0': 40, 'L43': 21, 'L44': 24, 'L45': 21}.items(): chk(f'6h scene collision-reject F25 {m}', str(c), sc[f'{m}|F25']['eval_c0_c2_4']['REJECT_COLLISION'])
# 6g: 이력 간격(장면 입력이 덮는 거리), 정지 응답, GT 지표
chk('6g scene span_m B15', 1.44, g6['history']['nl|B15']['span_m_median']); chk('6g scene span_m B25', 2.24, g6['history']['nl|B25']['span_m_median'])
chk('6g val_manual B0 B15 ADE', .382, g6['gt']['val_manual']['arms']['B0|B15']['ade']); chk('6g val_manual B0 B25 ADE', .385, g6['gt']['val_manual']['arms']['B0|B25']['ade'])
chk('6g val_manual L B15 ADE', .211, g6['gt']['val_manual']['arms']['L|B15']['ade']); chk('6g val_manual L B25 ADE', .212, g6['gt']['val_manual']['arms']['L|B25']['ade'])
for k, c in {'B0|F25': '31/108', 'L|F25': '5/108'}.items(): chk(f'6g nl stop {k}', c, nl.get(k, {}).get('stop_c7_9'))
for k, c in {'B0|B25': '37/108', 'B0|B15': '36/108', 'L|B25': '4/108', 'L|B15': '11/108'}.items(): chk(f'6g nl stop {k}', c, nl.get(k, {}).get('stop_c7_9'))
# 6f: GPU BF16 동치성 판정과 packed B=4 손실 차
for fx in ('f1_straight', 'f6_left', 'inplace', 'f6_right', 'stop_still'):
    chk(f'6f GPU S1 {fx}', 'PASS', f6['fixtures'][fx]['S1']['verdict']); chk(f'6f GPU S0 {fx}', 'INCONCLUSIVE', f6['fixtures'][fx]['S0']['verdict'])
a = f6['accum4']
chk('6f accum4 packed loss_rel', 0.00264, a['online_packed_vs_cached_micro']['compare']['loss_rel'], 0.00001); chk('6f accum4 packed verdict', 'FAIL', a['online_packed_vs_cached_micro']['verdict'])
chk('6f accum4 micro verdict', 'PASS', a['online_micro_vs_cached_micro']['verdict'])
with open(out, 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f); w.writerow(['항목', '보고서 값', '원본 값', '판정']); w.writerows(rows)
from collections import Counter
print(Counter(r[3] for r in rows))
for r in rows:
    if r[3] != 'MATCH': print(r)
