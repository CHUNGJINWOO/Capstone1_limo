#!/usr/bin/env python3
"""vnet4 결과 집계(여러 행렬 폴더 병합, 유효 실행만). 사용: aggregate_vnet4.py <폴더1> [<폴더2> ...]
표 1 크기·QoS·패킷 구성과 Depth 프레임 손실(원인 분석)  표 2 혼합 구성 vs 단일  표 3 디코더 오류 내성.
모형 예측(참고): BestEffort 에서 프레임이 *모든* 패킷을 받아야 성립하면 생존율=(1-p)^n. n = 프레임 패킷 수 = ceil(컨테이너 크기 / 조각 크기),
 조각 크기: Fast DDS 기본 = IP 조각 1480 B(데이터그램 ≤ 약 63.5 KB 하나가 IP 단편화), Cyclone 기본 = DDSI 조각 ≈ 1344 B. (크기: flat_01 컨테이너 p50 KB — zstd3 60, rvl 89, lz4 106, raw 500)"""
import json, math, statistics, sys
KB = {'zstd3': 60, 'rvl': 89, 'lz4': 106, 'raw': 500}; P = {'none': 0, 'loss0.5': .005, 'loss2': .02}
runs = []
for d in sys.argv[1:]:
    for r in json.load(open(d + '/runs.json')):
        if d.rstrip('/').endswith('vnet4_matrix_run01') and 'cyclonedds' in (r['rmw_ctl'], r['rmw_depth']): continue   # run01 의 Cyclone 포함 실행은 기동 실패(부분 데이터) → 집계 제외
        if r['ok'] and (r['metrics'].get('central_logs_tail') or r['metrics'].get('topics', {}).get('/odom', {}).get('windows')): r['dir'] = f"{d}/{r['name']}"; runs.append(r)   # 로그 없는(프로세스 미기동) 실행 제외
def m2(r): return json.load(open(r['dir'] + '/metrics2.json'))
def W(m, tp, names=('STEADY', 'POST')):
    for n in names:
        w = m['topics'].get(tp, {}).get('windows', {}).get(n)
        if w: return w
    return {}
print('## 표 1 — Depth 프레임 손실 원인 분석 (E1 크기 스윕, E2 Reliable, E3 패킷 구성 반대 시험)\n')
print('| 시험 | RMW | 코덱(크기 KB) | QoS | 링크 손실 | Depth 손실 % | 모형 예측 손실 % (조각 n) | 사용가능 % | Depth Age p99 ms | 제어 Age p99/max ms | IP 조각 패킷 / 단편화 데이터그램 / 조각수 p50 | 수신 IP 재조립 OK/실패 | UDP 수신버퍼 오류 | netem 드롭/전송 패킷 |')
print('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for r in runs:
    n = r['name']
    if not n.startswith('E'): continue
    m = m2(r); w = W(m, '/depth'); c = W(m, '/ctrl'); nd = m.get('net_diag', {}); pc = nd.get('pcap_edge_veth', {}) or {}; sc = nd.get('snmp_central_delta', {}); ip = sc.get('Ip', {}); ud = sc.get('Udp', {}); q = nd.get('qdisc_edge') or {}
    ln = n.split('__')[-1]; p = P.get(ln, float('nan')); kb = KB[r['depth']]; frag = 1344 if r['rmw_depth'] == 'cyclonedds' and 'large' not in n else (1400 if 'mtu1400' in n else 1480)
    if 'large' in n: frag = 1480
    nn = math.ceil(kb * 1024 / frag); pred = (1 - (1 - p) ** nn) * 100 if ('rel' not in n and p == p) else float('nan')
    qos = 'Reliable' if r['env'].get('DEPTH_QOS') == 'rel' else 'BestEffort'
    print(f"| {n.split('__')[0]} | {r['rmw_depth']} | {r['depth']}({kb}) | {qos} | {ln} | {w.get('loss_pct')} | {pred:.0f} (n={nn}) | {w.get('usable_pct')} | {(w.get('age_ms') or {}).get('p99')} | {(c.get('age_ms') or {}).get('p99')}/{(c.get('age_ms') or {}).get('max')} | {pc.get('ip_fragment_packets')} / {pc.get('datagrams_fragmented')} / {pc.get('fragments_per_fragmented_datagram_p50')} | {ip.get('ReasmOKs')}/{ip.get('ReasmFails')} | {ud.get('RcvbufErrors')} | {q.get('dropped')}/{q.get('sent_pkts')} |")
print('\n## 표 2 — 혼합 구성 vs 단일 구성 (Depth = Zstd3, 반복 평균; 단일 구성은 run02 세트 A)\n')
import glob
A = json.load(open('results/vnet3_matrix_run02/runs.json')); A = [a for a in A if a['ok'] and a['set'] == 'A']
def single(rmw, cond): return [json.load(open(f"results/vnet3_matrix_run02/{a['dir']}/metrics2.json")) for a in A if a['rmw'] == rmw and a['cond'] == cond]
def ag(v, nd=1):
    v = [x for x in v if x is not None]; return '—' if not v else f'{statistics.mean(v):.{nd}f}'
print('| 조건 | 구성 | n | 구간 | Depth 손실 % | Depth 사용가능 % | Depth Age p99 | 제어 Age p99 | 제어 Age max | CPU edge/central/라우터 % | 제어 손실 % |')
print('|---|---|---|---|---|---|---|---|---|---|---|')
conds = ['normal', 'loss2', 'delay20_loss5', 'rate10m', 'outage2s', 'outage8s']
for cond in conds:
    wins = ['PRE', 'OUTAGE', 'RECOVERY', 'POST'] if 'outage' in cond else ['STEADY']
    cfgs = [('단일 cyclonedds', single('cyclonedds', cond)), ('단일 zenoh', single('zenoh', cond)),
            ('혼합 ctl=cyclone/depth=zenoh', [m2(r) for r in runs if r['name'].startswith('M__ctl-cyclonedds__depth-zenoh') and f'__{cond}__' in r['name']]),
            ('혼합 ctl=zenoh/depth=cyclone', [m2(r) for r in runs if r['name'].startswith('M__ctl-zenoh__depth-cyclonedds') and f'__{cond}__' in r['name']])]
    for label, M in cfgs:
        if not M: continue
        for w in wins:
            g = lambda tp, k, sub=None: [ ((x.get(k) or {}).get(sub) if sub else x.get(k)) for x in [m['topics'].get(tp, {}).get('windows', {}).get(w) for m in M] if x]
            print(f"| {cond} | {label} | {len(M)} | {w} | {ag(g('/depth', 'loss_pct'))} | {ag(g('/depth', 'usable_pct'))} | {ag(g('/depth', 'age_ms', 'p99'))} | {ag(g('/ctrl', 'age_ms', 'p99'))} | {ag(g('/ctrl', 'age_ms', 'max'))} | — | {ag(g('/ctrl', 'loss_pct'))} |")
print('\n## 표 3 — 디코더 오류 내성 (손상 10 % 주입, Cyclone, 정상 링크)\n')
print('| 코덱 | 정책 | Central 비정상 종료 | 손상 주입 프레임 | 주입 프레임 처리(모드/결과) | 잘못된 픽셀 수용 | 정상 프레임 오폐기 | 전체 status | Central 마지막 로그 |')
print('|---|---|---|---|---|---|---|---|---|')
for r in runs:
    if r['name'].startswith('F__'):
        m = m2(r); f = m.get('fault_injection') or {}
        print(f"| {r['depth']} | {r['env'].get('POLICY')} | {m['central_crashed']} | {f.get('corrupted_frames')} | {f.get('by_mode_status')} | {f.get('wrong_pixels_accepted')} | {f.get('clean_frames_rejected')} | {f.get('status_totals')} | {list(m['central_logs_tail'].values())[:1]} |")
