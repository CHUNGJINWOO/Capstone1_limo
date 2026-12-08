"""통제 실험(S2)의 구간·자원·오차 분석(읽기 전용). 사용: clk_s2_analyze.py [--out <새 jsonl>] <실행 폴더>...

입력: 실행 폴더의 events·로그·상태 기록과 보존 원자료의 link.pcap. pcap에서는 시각·주소·GUID 앞부분·하위 메시지 종류·길이만 읽는다.
시각은 모두 이 PC의 벽시각[s]. 구간 값은 ms. **기록이 없는 구간은 null이며 성공으로 세지 않는다.**
구간: A 명령→보고기 main, B main→참가자 공지, C 공지→Central 첫 응답(발견), D 첫 응답→인증 첫 메시지, E 인증→첫 보호 메시지(인증),
F 보호→보고기 쪽 매칭 / Fg 보호→Central 그래프 반영(Endpoint 발견), G 매칭→Central 첫 상태 수신, H 수신→감시기 래치(장애 판정),
I 래치→소비 측 차단(권한 회수), J 차단→마지막 바퀴 비영(정지), K 차단→Central 목표 게이트 해제(0.2 s 표본).
"""
import json
import re
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rtps_join as rtps                                          # noqa: E402

REPO = Path(__file__).resolve().parents[3]
EDGE, CENTRAL = '10.77.0.1', '10.77.0.2'


def lines(path):
    try:
        return path.read_text(errors='replace').splitlines()
    except OSError:
        return []


def jsonl(path):
    out = []
    for x in lines(path):
        try:
            out.append(json.loads(x))
        except ValueError:
            pass
    return out


def ms(a, b):
    return None if a is None or b is None else round((b - a) * 1000, 1)


def pct(values, q):
    v = sorted(values)
    return None if not v else v[min(len(v) - 1, int(q * len(v)))]


def capture(pcap, t0):
    """(central prefix, 새 참가자 정보, Central 주기 공지 시각, 패킷 목록[(t, src, 길이, spdp 여부)])."""
    central, born, periodic, flat, pair = None, {}, [], [], []
    for t, src, prefix, body, n in rtps.packets(str(pcap)):
        subs = list(rtps.submessages(body))
        labels = [rtps.label(k, d) for k, d in subs]
        dst = next((bytes(d[:12]) for k, d in subs if k == 0x0e and len(d) >= 12), None)
        spdp = 'DATA:SPDP' in labels
        flat.append((t, src, n, spdp))
        born.setdefault(prefix, (t, src))
        if src == CENTRAL:
            central = central or prefix
            if spdp and dst is None and (not periodic or t - periodic[-1] > 0.02):
                periodic.append(t)
        if t0 is not None and t >= t0 - 0.05:
            pair.append((t, src, prefix, dst, labels))
    info = {}
    if t0 is not None:
        new = next((p for p, (t, s) in born.items() if s == EDGE and t0 - 0.05 <= t <= t0 + 2.0), None)
        if new is not None and central is not None:
            mine = [(t, s, p, d, lb) for t, s, p, d, lb in pair if (p == new and d in (central, None)) or (p == central and d == new)]
            first = lambda cond: next((t for t, s, p, d, lb in mine if cond(t, p, d, lb)), None)
            info['participant'] = first(lambda t, p, d, lb: p == new and 'DATA:SPDP' in lb)
            info['central_first'] = first(lambda t, p, d, lb: p == central and d == new)
            auth = first(lambda t, p, d, lb: d is not None and any(x.endswith(':AUTH_HANDSHAKE') for x in lb))
            info['auth_first'] = auth
            info['secure_first'] = None if auth is None else first(
                lambda t, p, d, lb: t >= auth and d is not None and 'SEC_PREFIX' in lb)
            info['prefix'] = new.hex()[:8]
    return central, info, periodic, flat


def analyze(run):
    r = {'run': run.name, 'missing': []}
    m = re.match(r'[a-z0-9]+-(?:p)?(\w+?)-(early|mid|late|steady)-r(\d+)', run.name)
    r.update(cond=m.group(1) if m else None, phase=m.group(2) if m else None, rep=int(m.group(3)) if m else None)
    xml = ''.join(lines(run / 'link_static_peers_net.xml'))
    a = re.search(r'<leaseAnnouncement><sec>(\d+)</sec><nanosec>(\d+)</nanosec>', xml)
    r['announce_ms'] = int(a.group(1)) * 1000 + int(a.group(2)) // 1000000 if a else 3000
    ev = [x.split(' ', 1) for x in lines(run / 'events.txt')]
    t0 = next((float(t) for t, c in ev if c.strip() == 'clock_second'), None)
    nz = []
    for x in lines(run / 'edge_out.csv'):
        if x.count(',') == 2:
            t, v, w = map(float, x.split(','))
            if abs(v) > 1e-4 or abs(w) > 1e-4:
                nz.append(t)
    net = jsonl(run / 'net_status.jsonl.events')
    rep = {}
    for x in lines(run / ('clock_second.log' if t0 else 'clock.log')):
        if x.startswith('edge_clock: TRACE '):
            d = json.loads(x[len('edge_clock: TRACE '):])
            rep.setdefault(d['stage'], d)
    r['trace'] = bool(rep)
    ra = next((json.loads(x)['archive'] for x in [''.join(lines(run / 'raw_evidence.json'))] if x), None)
    pcap = REPO / ra / '00_ipc/link.pcap' if ra else None
    central, info, periodic, flat = (None, {}, [], [])
    if pcap and pcap.is_file():
        central, info, periodic, flat = capture(pcap, t0)
    else:
        r['missing'].append('pcap')
    if t0 is not None:
        after = lambda cond: next((e['t_wall'] for e in net if e.get('t_wall', 0) > t0 and cond(e)), None)
        t = lambda stage: rep.get(stage, {}).get('t_wall')
        session = rep.get('node_ready', {}).get('session')
        det = after(lambda e: e.get('event') == 'clock_gate' and not e.get('ok'))
        rx = after(lambda e: e.get('event') == 'trace_health_first' and (session is None or e.get('session') == session))
        latch = after(lambda e: e.get('event') == 'trace_monitor_latch')
        graph = after(lambda e: e.get('event') == 'trace_graph' and e.get('topic') == '/edge/clock_health' and e.get('publishers', 0) >= 2)
        last = max((x for x in nz if t0 < x <= t0 + 10), default=None)
        disarm = next((d['t'] for d in jsonl(run / 'driver_topics.jsonl')
                       if d.get('topic') == 'gate' and d['t'] > t0 and d['data'].get('armed') is not True), None)
        p, c = info.get('participant'), info.get('central_first')
        prev = max((x for x in periodic if p and x < p), default=None)
        nxt = min((x for x in periodic if p and x > p), default=None)
        gaps = [b - a for a, b in zip(periodic, periodic[1:])]
        r.update(announce_interval_ms=round(statistics.median(gaps) * 1000, 1) if len(gaps) >= 2 else None,
                 prefix=info.get('prefix'), central_prefix=central.hex()[:8] if central else None,
                 achieved_phase_ms=ms(prev, p), to_next_announce_ms=ms(p, nxt),
                 A=ms(t0, t('process_main')), B=ms(t('process_main'), p), C=ms(p, c), D=ms(c, info.get('auth_first')),
                 E=ms(info.get('auth_first'), info.get('secure_first')), F=ms(info.get('secure_first'), t('matched_health')),
                 Fg=ms(info.get('secure_first'), graph), G=ms(t('matched_health'), rx), H=ms(rx, latch), I=ms(latch, det),
                 J=ms(det, last), K=ms(det, disarm), detect_ms=ms(t0, det), stop_ms=ms(t0, last),
                 first_second_probe_reply_ms=ms(t0, after(lambda e: e.get('event') == 'trace_probe_second_reply')),
                 latch_via=next((e.get('via') for e in net if e.get('t_wall', 0) > t0 and e.get('event') == 'trace_monitor_latch'), None),
                 valid=bool(det is not None and any(det - 0.5 <= x <= det for x in nz)))
        r['missing'] += [k for k in 'A B C D E F Fg G H I J K detect_ms stop_ms achieved_phase_ms'.split() if r.get(k) is None]
        window = (t0 - 10.0, t0 - 0.5)
    else:
        window = (nz[0], nz[-1]) if len(nz) > 1 else None
        r['valid'] = window is not None
    if window:
        lo, hi = window
        dur = max(1e-6, hi - lo)
        cpu = [float(x.split(',')[1]) for x in lines(run / 'host_resources.csv')[1:] if lo <= float(x.split(',')[0]) <= hi]
        r.update(window_s=round(dur, 1), cpu_mean=round(statistics.mean(cpu), 1) if cpu else None, cpu_max=max(cpu, default=None))
        inw = [(src, n, s) for t, src, n, s in flat if lo <= t <= hi]
        for name, src in (('edge', EDGE), ('central', CENTRAL)):
            r[name + '_kB_s'] = round(sum(n for s, n, _ in inw if s == src) / dur / 1000, 1) if inw else None
            r[name + '_spdp_pkt_s'] = round(sum(1 for s, _, f in inw if s == src and f) / dur, 1) if inw else None
            r[name + '_spdp_kB_s'] = round(sum(n for s, n, f in inw if s == src and f) / dur / 1000, 2) if inw else None
        age = [float(p[2]) for p in (x.split(',') for x in lines(run / 'age_log.csv')) if p[0] == 'ldc' and lo <= float(p[1]) <= hi]
        r.update(depth_n=len(age), depth_age_p50=pct(age, .5), depth_age_p95=pct(age, .95), depth_age_max=max(age, default=None))
        off = sorted(e['t_wall'] - e['t_mono'] for e in net if 't_mono' in e)
        if off:
            r['wall_mono_spread_ms'] = round((off[-1] - off[0]) * 1000, 3)
            bound, rtt = [], []
            for d in jsonl(run / 'net_status.jsonl'):
                s = (d.get('adapter') or {}).get('clock_sync') or {}
                if lo <= d.get('t_mono', 0) + off[len(off) // 2] <= hi:
                    bound += [max(abs(s[k]) for k in ('bound_lo_ns', 'bound_hi_ns'))] if s.get('bound_lo_ns') is not None else []
                    rtt += [s['probe_rtt_ns']] if s.get('probe_rtt_ns') is not None else []
            r.update(clock_bound_max_ms=round(max(bound) / 1e6, 3) if bound else None,
                     probe_rtt_p50_ms=round(pct(rtt, .5) / 1e6, 3) if rtt else None,
                     probe_rtt_max_ms=round(max(rtt) / 1e6, 3) if rtt else None)
    for x in lines(run / 'resources.txt'):
        p = x.split()
        if len(p) == 4 and p[0] == 'proc' and p[1] == 'net' and float(p[3]) > 0:
            r['net_proc_cpu_pct'] = round(100 * float(p[2]) / float(p[3]), 1)
    done = re.search(r'PCAP_META_DONE .*lag_ms median ([\d.-]+) p99 ([\d.-]+) max ([\d.-]+)', ''.join(lines(run / 'pcap.log')))
    if done:
        r.update(capture_lag_ms_median=float(done.group(1)), capture_lag_ms_p99=float(done.group(2)), capture_lag_ms_max=float(done.group(3)))
    return r


def summary(rows):
    cells = {}
    for r in rows:
        cells.setdefault((r['announce_ms'], r['phase'], r['trace']), []).append(r)
    print('announce phase    trace n valid | detect min/med/max/sd | stop max | wait C min/med/max | >1600 >2200 | cpu  spdp_c/s depth_p95 bound_max')
    for key in sorted(cells, key=str):
        g = cells[key]
        v = [r for r in g if r.get('valid')]
        col = lambda k, rs=v: [r[k] for r in rs if r.get(k) is not None]
        stat = lambda x: '-' if not x else '%.0f/%.0f/%.0f' % (min(x), statistics.median(x), max(x))
        d = col('detect_ms')
        avg = lambda k: '-' if not col(k, g) else '%.2f' % statistics.mean(col(k, g))
        print('%-8s %-8s %-5s %d %d | %s/%s | %s | %s | %d %d | %s %s %s %s' % (
            key[0], key[1], key[2], len(g), len(v), stat(d), '%.0f' % statistics.stdev(d) if len(d) > 1 else '-',
            max(col('stop_ms'), default='-'), stat(col('C')), sum(x > 1600 for x in d), sum(x > 2200 for x in col('stop_ms')),
            avg('cpu_mean'), avg('central_spdp_pkt_s'), avg('depth_age_p95'), avg('clock_bound_max_ms')))


def main():
    args = sys.argv[1:]
    out = None
    if args[:1] == ['--out']:
        out, args = args[1], args[2:]
    rows = [analyze(Path(a).resolve()) for a in args if Path(a).is_dir()]
    text = ''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows)
    if out:
        with open(out, 'x') as f:                                  # 기존 결과를 덮어쓰지 않는다
            f.write(text)
    else:
        sys.stdout.write(text)
    summary(rows)


if __name__ == '__main__':
    main()
