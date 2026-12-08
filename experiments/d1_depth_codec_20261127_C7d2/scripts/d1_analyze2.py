#!/usr/bin/env python3
"""D1 분석 v2 — 원자료(samples_*.csv, link_events.txt)를 *구간별*로 다시 분석한다(원자료 불변, 새 파일 metrics2.json 만 씀).
D1 중간 검토 지시 반영: Depth 수신율만이 아니라 ① Data Age(p50/p95/p99/max) ② **오래된 프레임 폐기**(수신은 됐으나 Age>예산 → 사용 불가로 계산) ③ 제어 메시지 p99·최대
④ **단절 구간의 손실과 복구 후 정상 상태의 손실을 분리**. 구간 정의(단절이 있는 실행):
  PRE      stamp < down                                     (단절 전 정상 상태)
  OUTAGE   down ≤ stamp ≤ up                                (링크가 내려가 있던 시각에 *발행된* 표본 — 손실·지연 모두 정상)
  RECOVERY up < stamp < t_settle                            (복구 직후: t_settle = up 이후 3연속 신선 표본이 처음 나오는 *발행* 시각 + 1 s)
  POST     stamp ≥ t_settle                                 (복구 후 정상 상태)
  단절이 없는 실행은 전체를 STEADY 로 본다(처음 1 s 는 discovery 영향 제외).
표본 기대 집합: 토픽별 첫 순번 k0 부터 보낸 개수만큼 연속(손실로 첫 표본이 없으면 ±1 오차 가능 — 구간 경계 근처에서만 영향).
사용: d1_analyze2.py <실행 폴더> <depth 모드>"""
import csv, glob, json, math, struct, sys
import collections
from collections import defaultdict
from pathlib import Path
BUDGET = {'/imu': 100, '/odom': 200, '/scan': 300, '/depth': 380, '/ctrl': 200}
PER = {'/imu': 0.01, '/odom': 0.02, '/scan': 0.1, '/depth': 1 / 15, '/ctrl': 0.05}
def pct(v, p):
    v = sorted(v); return round(v[min(len(v) - 1, int(p * len(v)))], 2) if v else None
def analyze2(run: Path, depth: str) -> dict:
    sent = {}
    for pf in sorted(glob.glob(str(run / 'pub*.txt'))):          # vnet3: pub.txt / vnet4: pub_<group>.txt (그룹별 발행기)
        t = Path(pf).read_text()
        if 'sent=' in t: sent.update({k: v for k, v in eval(t.split('sent=', 1)[1].split('}', 1)[0] + '}').items() if v})
    cs = [l for f in sorted(glob.glob(str(run / 'central*.txt'))) for l in Path(f).read_text().splitlines() if 'ctrl_sent=' in l and not l.split('ctrl_sent=')[1].startswith('0 ')]
    sent['ctrl'] = int(cs[-1].split('ctrl_sent=')[1].split()[0]) if cs else 0
    ev = {}
    for l in (run / 'link_events.txt').read_text().splitlines():
        k, t = l.split(); ev[k] = float(t)
    rows = defaultdict(dict)       # topic -> k -> (stamp, recv)  (중복은 가장 빠른 수신)
    status_of = {}
    for f in sorted(glob.glob(str(run / 'samples_central*.csv')) + glob.glob(str(run / 'samples_edge*.csv'))):
        if f.endswith('.corrupt.csv'): continue
        if True:
            for r in csv.DictReader(open(f)):
                if r['topic'] == '/tf_static': continue
                k = int(r['k']); v = (float(r['stamp']), float(r['recv']), r['ok'] == '1')
                if r.get('status'): status_of[(r['topic'], k)] = r['status']
                if k not in rows[r['topic']] or v[1] < rows[r['topic']][k][1]: rows[r['topic']][k] = v
    out = {'depth_mode': depth, 'link_events': ev, 'topics': {}, 'env': (run / 'env.txt').read_text().strip() if (run / 'env.txt').exists() else ''}
    topics = ['/scan', '/imu', '/odom', '/ctrl'] + (['/depth'] if depth != 'none' else [])
    outage = 'down' in ev and 'up' in ev
    for tp in topics:
        per, bud = PER[tp], BUDGET[tp]; R = rows.get(tp, {})
        if not R: out['topics'][tp] = {'error': 'no samples'}; continue
        n_sent = sent.get(tp.strip('/'), 0); k0 = min(R); expected = list(range(k0, k0 + n_sent))
        stamp_of = lambda k: (R[k][0] if k in R else (R[k0][0] + (k - k0) * per))     # 미수신 순번의 발행 시각은 등간격으로 복원
        t_first = stamp_of(k0)
        windows = {}
        if outage:
            down, up = ev['down'], ev['up']
            # 복구 정착 시각: up 이후 3연속 신선 수신이 처음 나온 순번의 stamp + 1 s
            streak = 0; t_settle = None
            for k in sorted(R, key=lambda k: R[k][1]):
                s, rc, _ = R[k]
                if rc < up: continue
                streak = streak + 1 if (rc - s) * 1e3 <= bud else 0
                if streak >= 3: t_settle = s + 1.0; break
            t_settle = t_settle if t_settle else up + 1e9
            windows = {'PRE': lambda s: s < down, 'OUTAGE': lambda s: down <= s <= up, 'RECOVERY': lambda s: up < s < t_settle, 'POST': lambda s: s >= t_settle}
        else:
            windows = {'STEADY': lambda s: s >= t_first + 1.0}
        res = {}
        for name, fn in windows.items():
            ks = [k for k in expected if fn(stamp_of(k))]; got = [k for k in ks if k in R]
            ages = [(R[k][1] - R[k][0]) * 1e3 for k in got]; fresh = [a for a in ages if a <= bud]; stale = len(got) - len(fresh)
            recv_sorted = sorted(R[k][1] for k in got); gaps = [(recv_sorted[i] - recv_sorted[i - 1]) * 1e3 for i in range(1, len(recv_sorted))]
            res[name] = {'expected': len(ks), 'delivered': len(got), 'loss_pct': round(100 * (len(ks) - len(got)) / len(ks), 2) if ks else None,
                         'stale_discarded': stale, 'usable_pct': round(100 * len(fresh) / len(ks), 2) if ks else None,
                         'age_ms': {'p50': pct(ages, .5), 'p95': pct(ages, .95), 'p99': pct(ages, .99), 'max': round(max(ages), 2) if ages else None},
                         'jitter_p99_ms': pct([abs(g - per * 1e3) for g in gaps], .99), 'max_gap_ms': round(max(gaps), 1) if gaps else None,
                         'integrity_fail': sum(1 for k in got if not R[k][2])}
        out['topics'][tp] = {'budget_ms': bud, 'windows': res}
    out['central_logs_tail'] = {Path(f).name: Path(f).read_text().strip().splitlines()[-1][:300] for f in sorted(glob.glob(str(run / 'central*.txt'))) if Path(f).read_text().strip()}
    out['central_crashed'] = any('Traceback' in Path(f).read_text() or 'died=' in Path(f).read_text() and 'died=None' not in Path(f).read_text() for f in glob.glob(str(run / 'central*.txt')))
    cf = glob.glob(str(run / 'samples_edge*.corrupt.csv'))
    if cf:   # 손상 주입 판정: 주입한 순번이 모두 거부됐는가, 정상 순번이 잘못 거부/오수용되지 않았는가
        cor = {int(r['k']): r['mode'] for f in cf for r in csv.DictReader(open(f))}
        res = collections.Counter(); bad = []
        for k, mode in cor.items():
            st = status_of.get(('/depth', k), 'NOT_RECEIVED'); res[(mode, st)] += 1
            if st == 'OK': bad.append((k, mode))     # OK = 복원 결과가 원본 SHA-1 과 같음 — 손상이 무해한 위치였거나(허용) 검사를 통과한 오수용(해시가 같으면 잘못된 데이터 아님)
        out['fault_injection'] = {'corrupted_frames': len(cor), 'by_mode_status': {f'{m}/{s}': c for (m, s), c in sorted(res.items())},
                                  'accepted_with_same_hash': len(bad), 'wrong_pixels_accepted': sum(1 for (t, k), v in status_of.items() if t == '/depth' and v == 'HASH_MISMATCH'),
                                  'clean_frames_rejected': sum(1 for (t, k), v in status_of.items() if t == '/depth' and k not in cor and v.startswith('REJECT')),
                                  'status_totals': dict(collections.Counter(v for (t, k), v in status_of.items() if t == '/depth'))}
    out['net_diag'] = net_diag(run)
    (run / 'metrics2.json').write_text(json.dumps(out, indent=1)); return out
def snmp_delta(a, b):
    def parse(p):
        d = {}; L = Path(p).read_text().splitlines()
        for i in range(0, len(L) - 1, 2):
            k, v = L[i].split(), L[i + 1].split()
            if k[0] == v[0]: d[k[0].rstrip(':')] = dict(zip(k[1:], map(int, v[1:])))
        return d
    A, B = parse(a), parse(b); return {proto: {f: B[proto][f] - A[proto][f] for f in fields if f in B[proto]} for proto, fields in (('Tcp', ['OutSegs', 'InSegs', 'RetransSegs', 'InErrs', 'OutRsts']), ('Udp', ['InDatagrams', 'OutDatagrams', 'InErrors', 'RcvbufErrors', 'SndbufErrors', 'NoPorts']), ('Ip', ['InReceives', 'OutRequests', 'ReasmReqds', 'ReasmOKs', 'ReasmFails', 'FragOKs', 'FragFails', 'FragCreates'])) if proto in A and proto in B}
def qdisc_drops(p):
    import re
    t = Path(p).read_text() if Path(p).exists() else ''; m = re.search(r'Sent (\d+) bytes (\d+) pkt \(dropped (\d+), overlimits (\d+)', t)
    return {'sent_pkts': int(m.group(2)), 'dropped': int(m.group(3))} if m else None
def pcap_stats(p):
    d = Path(p).read_bytes(); gh = struct.unpack('<IHHiIII', d[:24]); off = 24; link = gh[6]; pk = frag = 0; dg = {}; 
    while off + 16 <= len(d):
        ts, tu, cl, ol = struct.unpack('<IIII', d[off:off + 16]); off += 16; fr = d[off:off + cl]; off += cl
        eth = 14 if link == 1 else 0
        if len(fr) < eth + 20 or (link == 1 and fr[12:14] != b'\x08\x00'): continue
        ip = fr[eth:]; ihl = (ip[0] & 15) * 4; tot = struct.unpack('>H', ip[2:4])[0]; ident = struct.unpack('>H', ip[4:6])[0]; ff = struct.unpack('>H', ip[6:8])[0]
        if ip[9] != 17: continue
        pk += 1; mf = bool(ff & 0x2000); fo = ff & 0x1FFF
        if mf or fo: frag += 1
        key = (ip[12:16], ip[16:20], ident); dg.setdefault(key, [0, 0]); dg[key][0] += 1; dg[key][1] += tot - ihl
    sizes = sorted(v[1] for v in dg.values()); n = len(sizes)
    return {'udp_ip_packets': pk, 'ip_fragment_packets': frag, 'datagrams': n, 'datagram_payload_bytes_p50': sizes[n // 2] if n else None, 'datagram_payload_bytes_max': sizes[-1] if n else None,
            'datagrams_fragmented': sum(1 for v in dg.values() if v[0] > 1), 'fragments_per_fragmented_datagram_p50': sorted(v[0] for v in dg.values() if v[0] > 1)[sum(1 for v in dg.values() if v[0] > 1) // 2] if frag else None}
def net_diag(run):
    d = {}
    try: d['snmp_edge_delta'] = snmp_delta(run / 'snmp_edge_before.txt', run / 'snmp_edge_after.txt'); d['snmp_central_delta'] = snmp_delta(run / 'snmp_central_before.txt', run / 'snmp_central_after.txt')
    except Exception as e: d['snmp_error'] = repr(e)
    d['qdisc_edge'] = qdisc_drops(run / 'qdisc_edge.txt'); d['qdisc_central'] = qdisc_drops(run / 'qdisc_central.txt')
    if (run / 'edge.pcap').exists():
        try: d['pcap_edge_veth'] = pcap_stats(run / 'edge.pcap')
        except Exception as e: d['pcap_error'] = repr(e)
    return d
if __name__ == '__main__': print(json.dumps(analyze2(Path(sys.argv[1]), sys.argv[2]), indent=1, ensure_ascii=False))
