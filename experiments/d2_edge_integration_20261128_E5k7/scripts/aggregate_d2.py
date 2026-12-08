#!/usr/bin/env python3
"""D2 결합 행렬 집계(원자료 불변, 새 SUMMARY.md 만 씀). 사용: aggregate_d2.py <결과 폴더>
표시: 실제 사용 가능 Depth 프레임 비율(usable%) = 수신+Age 예산(380 ms) 이내, Age p95/p99/max, 제어(ctrl) Age p99/max, IP 조각 패킷 수(캡처한 실행만),
IP 재조립 실패(Reasm fails), Depth 디코드 시간, CPU·RSS(시험 프로세스; Python 시험 프로그램이라 *방향만 신뢰*), 단절 시 제어 backlog(복구 뒤 도착한 오래된 제어 수·최대 Age)."""
import csv, json, statistics as st, sys
from collections import defaultdict
from pathlib import Path
out = Path(sys.argv[1]); runs = json.load(open(out / 'runs.json'))
def win(m, tp, name): return ((m.get('topics') or {}).get(tp, {}).get('windows') or {}).get(name) or {}
def cpu(d):
    rows = defaultdict(list)
    try:
        for r in csv.DictReader(open(d / 'proc.csv')):
            if r['name'] in ('edge', 'central') and float(r['pids'] or 0) > 0: rows[r['name']].append((float(r['cpu_pct']), float(r['rss_mb'])))
    except OSError: return {}
    return {k: (round(st.median(c for c, _ in v), 1), round(max(c for c, _ in v), 1), round(max(r for _, r in v), 0)) for k, v in rows.items() if v}
def row(r):
    m = r['metrics']; d = out / r['name']; cond = r['cond']; ou = cond.startswith('outage')
    dw = win(m, '/depth', 'POST' if ou else 'STEADY'); cw = win(m, '/ctrl', 'POST' if ou else 'STEADY')
    nd = m.get('net_diag') or {}; pc = nd.get('pcap_edge_veth') or {}; ip = ((nd.get('snmp_central_delta') or {}).get('Ip') or {}); ipe = ((nd.get('snmp_edge_delta') or {}).get('Ip') or {})
    x = dict(name=r['name'], cond=cond, codec=r['codec'], ok=r['ok'], usable=dw.get('usable_pct'), loss=dw.get('loss_pct'), p95=(dw.get('age_ms') or {}).get('p95'), p99=(dw.get('age_ms') or {}).get('p99'), pmax=(dw.get('age_ms') or {}).get('max'),
             c99=(cw.get('age_ms') or {}).get('p99'), cmax=(cw.get('age_ms') or {}).get('max'), frag=pc.get('ip_fragment_packets'), reasm_fail=(ip.get('ReasmFails', 0) + ipe.get('ReasmFails', 0)), dec=None, cpu=cpu(d))
    if ou:
        ow = win(m, '/depth', 'OUTAGE'); rw = win(m, '/depth', 'RECOVERY'); co = win(m, '/ctrl', 'OUTAGE'); cr = win(m, '/ctrl', 'RECOVERY')
        x.update(out_usable=ow.get('usable_pct'), rec_loss=rw.get('loss_pct'), rec_p99=(rw.get('age_ms') or {}).get('p99'), ctrl_backlog_stale=co.get('stale_discarded'), ctrl_backlog_max=(co.get('age_ms') or {}).get('max'), ctrl_rec_p99=(cr.get('age_ms') or {}).get('p99'))
    t = ''.join((d / f).read_text() for f in ('central_all.txt',) if (d / f).exists())
    if 'depth_decode_ms_p50=' in t: x['dec'] = t.split('depth_decode_ms_p50=')[1].split()[0] + '/' + t.split('p99=')[1].split()[0]
    return x
rows = [row(r) for r in runs]
def med(v): v = [a for a in v if a is not None]; return round(st.median(v), 1) if v else None
def mx(v): v = [a for a in v if a is not None]; return round(max(v), 1) if v else None
L = ['# D2 결합 미들웨어 행렬 요약', '', f'원자료: `{out.name}/runs.json` + 실행별 폴더. 구성: Fast DDS UDP maxMessageSize 1200 + heartbeat 100 ms + Discovery Server(멀티캐스트 경로 없음) + Depth Reliable/KeepLast 2, MTU 1280, 코어 12-23 고정. **가상망·같은 호스트 시계·Python 시험 프로그램·노트북 CPU** — 실제 Tailscale/Wi-Fi/LIMO 아님.', '',
     f'실행 {len(rows)}회, 실패/무효 {sum(1 for r in rows if not r["ok"])}회.', '', '## A. 주력 구성(Zstd3) — 조건별, 반복 3회 중앙값 / 최악', '',
     '| 조건 | n | 사용가능% (최악) | Age p95 | Age p99 (최악) | Age max (최악) | 제어 Age p99 (최악) | 제어 Age max (최악) | IP 조각 패킷 | ReasmFails | Depth 디코드 p50/p99 ms |', '|---|---|---|---|---|---|---|---|---|---|---|']
by = defaultdict(list)
for x in rows: by[(x['name'].split('__')[0], x['codec'], x['cond'])].append(x)
for cond in ('normal', 'loss2', 'delay20_loss5', 'rate10m', 'outage2s', 'outage8s'):
    g = by.get(('A', 'zstd3', cond), [])
    if g: L.append(f"| {cond} | {len(g)} | {med([x['usable'] for x in g])} ({min(x['usable'] for x in g if x['usable'] is not None)}) | {med([x['p95'] for x in g])} | {med([x['p99'] for x in g])} ({mx([x['p99'] for x in g])}) | {med([x['pmax'] for x in g])} ({mx([x['pmax'] for x in g])}) | {med([x['c99'] for x in g])} ({mx([x['c99'] for x in g])}) | {med([x['cmax'] for x in g])} ({mx([x['cmax'] for x in g])}) | {[x['frag'] for x in g]} | {[x['reasm_fail'] for x in g]} | {g[0]['dec']} |")
L += ['', '(정상 상태 구간 STEADY, 단절 조건은 복구 후 정상 상태 POST. 사용가능% = 수신되고 Age ≤ 380 ms.)', '', '## A-단절 구간 분리 (반복별)', '', '| 실행 | 단절 중 Depth 사용가능% | 복구 직후 Depth 손실% | 복구 직후 Age p99 | 단절 중 제어: 복구 뒤 도착한 오래된 제어 수(폐기) / 최대 Age ms | 복구 직후 제어 Age p99 |', '|---|---|---|---|---|---|']
for x in rows:
    if 'out_usable' in x and x['name'].startswith('A'): L.append(f"| {x['name']} | {x['out_usable']} | {x['rec_loss']} | {x['rec_p99']} | {x['ctrl_backlog_stale']} / {x['ctrl_backlog_max']} | {x['ctrl_rec_p99']} |")
L += ['', '## C. 코덱 대안 (Zstd1·RVL, 반복 1회) — 같은 결합 구성', '', '| 코덱 | 조건 | 사용가능% | Age p99 | Age max | 제어 Age p99 | Depth 디코드 p50/p99 ms |', '|---|---|---|---|---|---|---|']
for x in rows:
    if x['name'].startswith('C'): L.append(f"| {x['codec']} | {x['cond']} | {x['usable']} | {x['p99']} | {x['pmax']} | {x['c99']} | {x['dec']} |")
L += ['', '## B. 발견 방식 대조 (단순 멀티캐스트 발견, 같은 결합 구성)', '', '| 실행 | 사용가능% | Age p99 | 제어 Age p99 |', '|---|---|---|---|']
for x in rows:
    if x['name'].startswith('B'): L.append(f"| {x['name']} | {x['usable']} | {x['p99']} | {x['c99']} |")
L += ['', '## CPU·메모리(시험 프로세스, 중앙값/최대 %CPU, 최대 RSS MB) — 반복 2·3(패킷 캡처 없음)만 의미', '', '| 실행 | Edge(발행 프로그램) | Central(수신·디코드) |', '|---|---|---|']
for x in rows:
    if x['name'].startswith('A') and '__r1' not in x['name'] and x['cond'] in ('normal', 'loss2'): L.append(f"| {x['name']} | {x['cpu'].get('edge')} | {x['cpu'].get('central')} |")
L += ['', '※ CPU 값은 Python 시험 프로그램(발행·압축 호출·수신·디코드·분석 샘플링 포함)이라 *LIMO 나 C++ 노드의 실제 점유가 아니다*. 방향만 참고.']
(out / 'SUMMARY.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L[:40]))
