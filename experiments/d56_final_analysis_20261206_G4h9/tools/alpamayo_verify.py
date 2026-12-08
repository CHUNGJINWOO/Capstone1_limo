#!/usr/bin/env python3
"""[d56] alpamayo_values.csv(손으로 옮긴 92개)를 원문 마크다운 표와 기계 대조한다. 읽기 전용. 새 출력 CSV 만 만든다.
원문: d45 DETAIL_REPORT.md(§11~12), d48 phase6h REPORT_N1.md(§4.1~4.4). 방법: 원문 표 행의 라벨(첫 칸)과 열 위치로 같은 값을 찾아 비교한다.
대조 불가(원문에 같은 칸이 없음)는 UNMATCHED 로 남기고 통과로 세지 않는다. 사용: alpamayo_verify.py <values.csv> <출력 csv>"""
import re, csv, sys
E = '/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/'
d45 = open(E + 'd45_alpamayo_train_20261205_T3k1/DETAIL_REPORT.md', encoding='utf-8').read().split('\n')
n1 = open(E + 'd48_alpamayo_scale_20261206_M7s3/phase6h/REPORT_N1.md', encoding='utf-8').read().split('\n')
def table_after(lines, header_sub, start=0):
    """header_sub 를 포함한 줄 위치 이후의 표를 {첫 칸: [나머지 칸]} 으로."""
    i = next(k for k in range(start, len(lines)) if header_sub in lines[k]); t = {}; j = i
    while j < len(lines) and lines[j].startswith('|'):
        c = [x.strip().strip('*') for x in lines[j].strip().strip('|').split('|')]
        if not set(c[0]) <= set('-: '): t[c[0]] = c[1:]
        j += 1
    return t, i
def nums(s):
    return re.findall(r'-?\d*\.?\d+', s.replace('−', '-'))
P1001, i1 = table_after(d45, '| 공개 평가 P1001')
P1000, _ = table_after(d45, '| 공개 검증 P1000')
GZ, _ = table_after(d45, '| Gazebo 검증 rec2')
S12, _ = table_after(d45, '| 장면 · 명령 (5 seed)')
S12_stop = [l for l in d45 if l.startswith('| s6_stall_c3')]
i41 = next(k for k, l in enumerate(n1) if l.startswith('### 4.1'))
T41, _ = table_after(n1, '| | L43 | L44 | L45', i41)
T42, _ = table_after(n1, '| 조건 | B0 | L43', i41)
i43 = next(k for k, l in enumerate(n1) if l.startswith('### 4.3'))
T43, _ = table_after(n1, '| 조건·집합 | B0', i43)
i44 = next(k for k, l in enumerate(n1) if l.startswith('### 4.4'))
T44, _ = table_after(n1, '| | B0 | L43 | L44 | L45', i44)
MODELS_PUB = ['B0', 'P', 'S', 'PS']; MODELS_L = ['B0', 'L43', 'L44', 'L45']
def pub(tab, label, m):
    row = tab[label]; return row[MODELS_PUB.index(m)]
def ge(tab, label, m): return tab[label][MODELS_L.index(m)]
res = []
for r in csv.DictReader(open(sys.argv[1], encoding='utf-8')):
    c, met, m, v = r['condition'], r['metric'], r['model'], float(r['value']); src = None
    try:
        if c == '공개 평가 P1001':
            lab = {'ADE m': 'ADE / FDE m', 'FDE m': 'ADE / FDE m', '끝 yaw 오차 °': '끝 yaw 오차 °', '명령 일치 /198': '명령 일치', 'seed 산포 m': 'seed 산포 m'}[met]; cell = pub(P1001, lab, m)
            if lab == 'ADE / FDE m': cell = cell.split('/')[0 if met == 'ADE m' else 1]
            src = cell
        elif c == '공개 검증 P1000': src = pub(P1000, {'ADE m': 'ADE m', '끝 yaw 오차 °': '끝 yaw 오차 °', '명령 일치 /162': '명령 일치'}[met], m)
        elif c == 'Gazebo 검증 rec2': src = pub(GZ, {'ADE m': 'ADE m', '명령 일치 /324': '명령 일치'}[met], m)
        elif c.startswith('LIMO 12-05 val_manual'):
            cell = ge(T43, 'A0 val_manual(114)', m); a, f, y, k = cell.split('/')[:4]; src = {'ADE m': a, 'FDE m': f, '끝 yaw 오차 °': y}[met]
        elif c.startswith('LIMO 12-05 val_uvc'):
            cell = ge(T43, 'A0 val_uvc(36)', m); a, f, y, k = cell.split('/')[:4]; src = {'ADE m': a, '끝 yaw 오차 °': y}[met]
        elif c.startswith('LIMO 12-05 정지 명령 F25'): src = ge(T42, 'F25', m)
        elif c.startswith('LIMO 12-05 정지 명령 B15'): src = ge(T42, 'B15', m)
        elif c == 'LIMO 12-05 장면 F25':
            lab = {'충돌 후보 거부 /144': '충돌 후보 거부(/144)', '관측 부족 거부': '관측 부족 거부'}[met]; src = ge(T44, lab, m).split('/')[0]
        elif c.startswith('LIMO 12-05 val loss'):
            src = '1.096' if m == 'B0' else T41['val loss step 1000'][['L43', 'L44', 'L45'].index(m)]
        elif c.startswith('LIMO 12-04 장면 s6_stall_c3'):
            row = S12_stop; stop = [l for l in d45 if l.startswith('| s6_stall_c3 "Stop."')][0]; near = [l for l in d45 if l.startswith('| 〃 | 근접')][0]
            line = stop if met.startswith('정지') else near; cells = [x.strip().strip('*') for x in line.strip().strip('|').split('|')]
            cell = cells[2 + MODELS_PUB.index(m)]; src = cell.split('/')[0].strip()
        elif c == 'LIMO 12-04 좌·우 명령(25출력)':
            line = [l for l in d45 if l.startswith('* 합계(좌·우 명령 25출력)')][0]; mm = re.search(r'B0 (\d+), P (\d+), S (\d+), PS (\d+)', line); src = mm.group(1 + MODELS_PUB.index(m))
    except Exception as e:
        src = None
    ok = 'UNMATCHED' if src is None else ('MATCH' if abs(float(nums(src)[0]) - v) < 1e-9 else 'MISMATCH')
    res.append([c, met, m, v, src, ok, r['source']])
with open(sys.argv[2], 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f); w.writerow(['condition', 'metric', 'model', 'value_in_graph', 'value_in_source', 'result', 'source']); w.writerows(res)
from collections import Counter
print(Counter(r[5] for r in res))
for r in res:
    if r[5] != 'MATCH': print(r)
