#!/usr/bin/env python3
"""D1 최종 분석 표 생성(원자료 불변). 사용: analysis_final.py <vnet4 폴더>... > FINAL_ANALYSIS.md
T1 IP ReasmFails 와 Depth 프레임 손실 건수 비교(둘을 같은 것으로 해석하지 않기 위한 대조)
T2 Zenoh 지연 원인 분리: 같은 조건에서 Depth 유무·연결 공유 여부별 소형 토픽 Age + TCP 재전송 카운터
T3 단일 RMW vs 혼합 RMW 전체 CPU 합계(정상 링크)
T4 MTU 1280 시험(패킷 캡처 기준 IP 단편화 유무)"""
import json, statistics, sys
dirs = sys.argv[1:]; V4 = []
for d in dirs:
    for r in json.load(open(d + '/runs.json')):
        if d.rstrip('/').endswith('vnet4_matrix_run01') and 'cyclonedds' in (r['rmw_ctl'], r['rmw_depth']): continue   # run01 의 Cyclone 포함 실행은 기동 실패(부분 데이터) → 집계 제외
        if r['ok'] and (r['metrics'].get('central_logs_tail') or r['metrics'].get('topics', {}).get('/odom', {}).get('windows')): r['dir'] = f"{d}/{r['name']}"; V4.append(r)
M2 = lambda r: json.load(open(r['dir'] + '/metrics2.json'))
def W(m, tp, names=('STEADY', 'POST')):
    for n in names:
        w = m['topics'].get(tp, {}).get('windows', {}).get(n)
        if w: return w
    return {}
ag = lambda v, nd=1: '—' if not [x for x in v if x is not None] else f"{statistics.mean([x for x in v if x is not None]):.{nd}f}"
print('## T1 — IP ReasmFails 는 Depth 프레임 손실 건수가 아니다 (같은 실행에서 두 값을 나란히)\n')
print('| 실행 | Depth 보낸 프레임 | Depth 손실 프레임 | 수신 쪽 IP 재조립 시도(조각 수) | 재조립 성공(ReasmOKs) | ReasmFails | UDP InErrors/RcvbufErrors | netem 드롭 패킷 | 해석 |')
print('|---|---|---|---|---|---|---|---|---|')
for r in V4:
    if not r['name'].startswith(('E1', 'E3', 'E4')) or r['rmw_depth'] != 'fastrtps': continue
    m = M2(r); w = W(m, '/depth'); sc = (m.get('net_diag') or {}).get('snmp_central_delta') or {}; ip = sc.get('Ip', {}); ud = sc.get('Udp', {}); q = (m['net_diag'].get('qdisc_edge') or {})
    lost = (w.get('expected') or 0) - (w.get('delivered') or 0)
    print(f"| {r['name']} | {w.get('expected')} | {lost} | {ip.get('ReasmReqds')} | {ip.get('ReasmOKs')} | {ip.get('ReasmFails')} | {ud.get('InErrors')}/{ud.get('RcvbufErrors')} | {q.get('dropped')} | ReasmFails/손실 프레임 = {('%.1f' % (ip.get('ReasmFails', 0) / lost)) if lost else '—'} |")
print('\n주: ReasmFails 는 커널 IP 재조립 *실패 이벤트* 카운터(미완성 조각 대기열 만료·메모리 한도 퇴출 등)이며 프레임 수와 1:1 이 아니다(한 프레임이 여러 데이터그램·여러 조각 대기열이 될 수 있고, 한 프레임 손실이 여러 실패로 집계될 수 있다). 손실 *프레임* 수는 수신 순번(stamp) 기준 집계로만 센다.\n')
print('## T2 — Zenoh 지연 원인 분리 (HOL blocking 을 확정하지 않고 요인별 증거 대조)\n')
A = json.load(open('results/vnet3_matrix_run02/runs.json')); A = [a for a in A if a['ok']]
def a_metrics(s, rmw, cond): return [json.load(open(f"results/vnet3_matrix_run02/{a['dir']}/metrics2.json")) for a in A if a['set'] == s and a['rmw'] == rmw and a['cond'] == cond]
print('| 조건 | 구성 | n | 소형 토픽 odom Age p99/max | 제어 Age p99/max | Depth 손실 % / Age p99 | 비고 |')
print('|---|---|---|---|---|---|---|')
for cond in ('loss2', 'delay20_loss5'):
    rows = [('Zenoh 단일, Depth 포함(세트 A)', a_metrics('A', 'zenoh', cond)), ('Zenoh 단일, Depth 없음(세트 B)', a_metrics('B', 'zenoh', cond)) if cond == 'loss2' else ('Zenoh 단일, Depth 없음(세트 B)', []),
            ('Cyclone 단일, Depth 포함(세트 A)', a_metrics('A', 'cyclonedds', cond)), ('Cyclone 단일, Depth 없음(세트 B)', a_metrics('B', 'cyclonedds', cond) if cond == 'loss2' else [])]
    for label, M in rows:
        if not M: continue
        g = lambda tp, k, sub: [((m['topics'].get(tp, {}).get('windows', {}).get('STEADY') or {}).get(k) or {}).get(sub) for m in M]
        gd = lambda tp, k: [(m['topics'].get(tp, {}).get('windows', {}).get('STEADY') or {}).get(k) for m in M]
        print(f"| {cond} | {label} | {len(M)} | {ag(g('/odom', 'age_ms', 'p99'))}/{ag(g('/odom', 'age_ms', 'max'))} | {ag(g('/ctrl', 'age_ms', 'p99'))}/{ag(g('/ctrl', 'age_ms', 'max'))} | {ag(gd('/depth', 'loss_pct')) if any(x is not None for x in gd('/depth', 'loss_pct')) else '—'} / {ag(g('/depth', 'age_ms', 'p99')) if any(x is not None for x in g('/depth', 'age_ms', 'p99')) else '—'} | 같은 연결에 Depth {'있음' if 'Depth 포함' in label else '없음'} |")
    for label, pat in (('혼합: Zenoh=센서·제어만 / Cyclone=Depth', 'M__ctl-zenoh__depth-cyclonedds'), ('혼합: Zenoh=Depth만 / Cyclone=센서·제어', 'M__ctl-cyclonedds__depth-zenoh')):
        rs = [r for r in V4 if r['name'].startswith(pat) and f'__{cond}__' in r['name']]
        if not rs: continue
        M = [M2(r) for r in rs]; g = lambda tp, k, sub: [((m['topics'].get(tp, {}).get('windows', {}).get('STEADY') or {}).get(k) or {}).get(sub) for m in M]
        gd = lambda tp, k: [(m['topics'].get(tp, {}).get('windows', {}).get('STEADY') or {}).get(k) for m in M]
        tcp = [((m.get('net_diag') or {}).get('snmp_central_delta') or {}).get('Tcp', {}) for m in M]
        print(f"| {cond} | {label} | {len(M)} | {ag(g('/odom', 'age_ms', 'p99'))}/{ag(g('/odom', 'age_ms', 'max'))} | {ag(g('/ctrl', 'age_ms', 'p99'))}/{ag(g('/ctrl', 'age_ms', 'max'))} | {ag(gd('/depth', 'loss_pct'))} / {ag(g('/depth', 'age_ms', 'p99'))} | TCP 재전송 세그먼트(Central 수신 ns 델타) {ag([t.get('RetransSegs') for t in tcp], 0)}, Edge 쪽 {ag([((m['net_diag'].get('snmp_edge_delta') or {}).get('Tcp') or {}).get('RetransSegs') for m in M], 0)} |")
print('\n판독 기준: ① Depth 를 같은 Zenoh 연결에서 빼도(세트 B·혼합) 소형 토픽 Age 가 같이 길면 → *TCP 재전송 지연* 자체가 지배적(HOL 이 아니라 손실 복구). ② Depth 를 같이 실으면 소형 토픽 Age 가 더 길어지면 → 같은 연결·송신 큐 안에서 큰 프레임 *뒤에 줄 서는* 효과(큐잉·HOL) 기여. ③ 두 효과가 겹칠 수 있고 이 시험은 *송신 큐 길이·Zenoh 내부 우선순위 큐·애플리케이션(rclpy 단일 스레드) 큐*를 직접 계측하지 않았으므로 원인 확정은 미해결로 남긴다.\n')
print('## T3 — 단일 RMW vs 혼합 RMW CPU 합계 (정상 링크, 평균)\n')
print('| 구성 | n | Edge 프로세스 CPU % | Central CPU % | 라우터(zenohd) CPU % | 합계 % | 비고 |')
print('|---|---|---|---|---|---|---|')
def res_of(m): return m
def cpu_rows(label, mets):
    e = [x['edge']['cpu_mean'] for x in mets if 'edge' in x]; c = [x['central']['cpu_mean'] for x in mets if 'central' in x]; z = [x.get('zenohd', {}).get('cpu_mean', 0) for x in mets]
    if not e: return
    print(f"| {label} | {len(e)} | {ag(e)} | {ag(c)} | {ag(z)} | {ag([a + b + cz for a, b, cz in zip(e, c, z)])} | Python 시험 프로세스 포함(측정 도구 비중 큼) |")
res_single = lambda rmw: [json.load(open(f"results/vnet3_matrix_run02/{a['dir']}/metrics.json"))['resources'] for a in A if a['set'] == 'A' and a['rmw'] == rmw and a['cond'] == 'normal']
for rmw in ('fastrtps', 'fastrtps_tuned', 'cyclonedds', 'zenoh'): cpu_rows(f'단일 {rmw}', res_single(rmw))
for label, pat in (('혼합 ctl=cyclone/depth=zenoh', 'M__ctl-cyclonedds__depth-zenoh'), ('혼합 ctl=zenoh/depth=cyclone', 'M__ctl-zenoh__depth-cyclonedds')):
    cpu_rows(label, [json.load(open(r['dir'] + '/proc.csv.json')) if False else {} for r in []])
print('\n(혼합 구성의 프로세스 CPU 는 proc_sampler 가 이름별 합산 → run 폴더 proc.csv 에서 직접 계산 — 아래 표)\n')
import csv, collections
def proc_sum(d):
    res = collections.defaultdict(lambda: {'cpu': [], 'rss': []})
    for x in csv.DictReader(open(d + '/proc.csv')):
        if int(x['pids']) > 0: res[x['name']]['cpu'].append(float(x['cpu_pct'])); res[x['name']]['rss'].append(float(x['rss_mb']))
    return {k: {'cpu_mean': statistics.mean(v['cpu']), 'rss_max': max(v['rss'])} for k, v in res.items() if v['cpu']}
print('| 구성 | n | Edge CPU % | Central CPU % | zenohd CPU % | 합계 % | RSS 최대 MB(edge/central/zenohd) |')
print('|---|---|---|---|---|---|---|')
for label, pat in (('혼합 ctl=cyclone/depth=zenoh', 'M__ctl-cyclonedds__depth-zenoh'), ('혼합 ctl=zenoh/depth=cyclone', 'M__ctl-zenoh__depth-cyclonedds')):
    rs = [proc_sum(r['dir']) for r in V4 if r['name'].startswith(pat) and '__normal__' in r['name']]
    if rs: print(f"| {label} | {len(rs)} | {ag([x.get('edge', {}).get('cpu_mean') for x in rs])} | {ag([x.get('central', {}).get('cpu_mean') for x in rs])} | {ag([x.get('zenohd', {}).get('cpu_mean', 0) for x in rs])} | {ag([sum(v['cpu_mean'] for v in x.values()) for x in rs])} | {ag([x.get('edge', {}).get('rss_max') for x in rs], 0)}/{ag([x.get('central', {}).get('rss_max') for x in rs], 0)}/{ag([x.get('zenohd', {}).get('rss_max', 0) for x in rs], 0)} |")
print('\n## T4 — MTU 1280 시험(패킷 캡처 기준)\n')
print('| 구성 | 링크 손실 | Depth 손실 % | 사용가능 % | IP 조각 패킷 수 / 전체 UDP·IP 패킷 | 단편화 데이터그램 수 | 조각수 p50 | 수신 IP ReasmFails | netem 드롭 |')
print('|---|---|---|---|---|---|---|---|---|')
for r in V4:
    if r['name'].startswith('E5'):
        m = M2(r); w = W(m, '/depth'); nd = m.get('net_diag') or {}; pc = nd.get('pcap_edge_veth') or {}; ip = (nd.get('snmp_central_delta') or {}).get('Ip', {}); q = nd.get('qdisc_edge') or {}
        print(f"| {r['name'].split('__')[1]} | {r['name'].split('__')[-1]} | {w.get('loss_pct')} | {w.get('usable_pct')} | {pc.get('ip_fragment_packets')} / {pc.get('udp_ip_packets')} | {pc.get('datagrams_fragmented')} | {pc.get('fragments_per_fragmented_datagram_p50')} | {ip.get('ReasmFails')} | {q.get('dropped')} |")
