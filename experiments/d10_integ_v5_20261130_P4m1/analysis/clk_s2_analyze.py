"""통제 실험(S2)의 구간·전달·프로브·자원·오차 분석(읽기 전용). 사용: clk_s2_analyze.py [--out <새 jsonl>] <실행 폴더>...

판정의 기준점과 합격 여부는 **공식 점검(result.json)** 을 그대로 쓴다. 시작점 tf = 드라이버가 주입 명령을 쓰기 직전의 벽시각
(inject_ref.json). 그 파일이 없는 옛 실행은 result.json의 detect_ms와 감지 사건 시각에서 역산하고 'ref=derived'로 표시한다.
pcap에서는 시각·주소·GUID 앞부분·하위 메시지 종류·길이만 읽는다. 시각은 이 PC의 벽시각·단조 시각. 구간 값은 ms.
**기록이 없는 값은 null이며 성공으로 세지 않는다.**

구간: A tf→보고기 main(명령 전달 포함), B main→참가자 공지, C 공지→Central 다음 주기 공지(발견 대기), D 그 공지→인증 첫 메시지,
E 인증→첫 보호 메시지, F 보호→보고기 쪽 매칭, Fg 보호→Central 그래프 반영, G 매칭→Central 첫 상태 수신, H 수신→감시기 래치,
I 래치→소비 측 차단, J 차단→마지막 바퀴 비영, K 차단→Central 목표 게이트 해제(0.2 s 표본).

전달 분류(두 번째 보고기의 상태 발행마다): pre_match = 발행자 쪽에 맺어진 구독자가 없을 때 발행(전달 대상 아님),
not_received = 매칭 뒤 발행했는데 수신 기록 없음(수신 쪽 준비 전이었거나 유실 — 이 기록만으로 둘을 가르지 못한다),
received = 수신(지연 = 콜백 진입 − 발행 직전, 전달 + 실행기 대기).
"""
import json
import re
import statistics
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rtps_join as rtps                                          # noqa: E402

REPO = Path(__file__).resolve().parents[3]
EDGE, CENTRAL = '10.77.0.1', '10.77.0.2'
LATE_MS = 100.0                       # 수신 지연이 이보다 크면 'delayed'로 따로 센다(분류용. 합격 기준 아님)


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


def traces(path):
    out = []
    for x in lines(path):
        if x.startswith('edge_clock: TRACE '):
            try:
                out.append(json.loads(x[len('edge_clock: TRACE '):]))
            except ValueError:
                pass
    return out


def frames(pcap):
    """모든 IPv4 프레임(뒤 조각 포함)의 (시각, 송신 주소, 원래 길이). 전송 바이트는 이것으로 센다."""
    with open(pcap, 'rb') as f:
        if f.read(24)[:4] != b'\xd4\xc3\xb2\xa1':
            return
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            sec, usec, cap, orig = struct.unpack('<IIII', h)
            d = f.read(cap)
            if len(d) >= 34 and d[12:14] == b'\x08\x00':
                yield sec + usec * 1e-6, '.'.join(map(str, d[26:30])), orig


def capture(pcap, tf):
    central, born, periodic, spdp, pair = None, {}, [], [], []
    for t, src, prefix, body, n in rtps.packets(str(pcap)):
        subs = list(rtps.submessages(body))
        labels = [rtps.label(k, d) for k, d in subs]
        dst = next((bytes(d[:12]) for k, d in subs if k == 0x0e and len(d) >= 12), None)
        born.setdefault(prefix, (t, src))
        if 'DATA:SPDP' in labels:
            spdp.append((t, src, n))
        if src == CENTRAL:
            central = central or prefix
            if 'DATA:SPDP' in labels and dst is None and (not periodic or t - periodic[-1] > 0.02):
                periodic.append(t)
        if tf is not None and t >= tf - 0.05:
            pair.append((t, prefix, dst, labels))
    info = {}
    if tf is not None and central is not None:
        new = next((p for p, (t, s) in born.items() if s == EDGE and tf - 0.05 <= t <= tf + 2.0), None)
        if new is not None:
            mine = [x for x in pair if (x[1] == new and x[2] in (central, None)) or (x[1] == central and x[2] == new)]
            first = lambda cond: next((t for t, p, d, lb in mine if cond(t, p, d, lb)), None)
            info['prefix'] = new.hex()[:8]
            info['participant'] = first(lambda t, p, d, lb: p == new and 'DATA:SPDP' in lb)
            part = info['participant']
            info['announce'] = None if part is None else next((t for t in periodic if t > part), None)
            auth = first(lambda t, p, d, lb: d is not None and any(x.endswith(':AUTH_HANDSHAKE') for x in lb))
            info['auth'] = auth
            info['secure'] = None if auth is None else first(lambda t, p, d, lb: t >= auth and d is not None and 'SEC_PREFIX' in lb)
    return central, info, periodic, spdp


def delivery(second, net, tf, det):
    """두 번째 보고기의 상태 발행과 Central 수신의 대조."""
    pubs = [x for x in second if x['stage'] == 'health_publish']
    rx = {(e.get('session'), e.get('seq')): e for e in net if e.get('event') == 'trace_health_rx'}
    rows = []
    for p in pubs:
        e = rx.get((p['session'], p['seq']))
        kind = 'received' if e else ('pre_match' if not p.get('matched') else 'not_received')
        delay = None if not e else round((e['enter_mono'] - p['pub_mono']) * 1000, 2)
        rows.append({'seq': p['seq'], 'class': kind, 'matched_at_publish': p.get('matched'), 'publish_ms': ms(tf, p['pub_wall']),
                     'delay_ms': delay, 'handler_ms': e and e.get('handler_ms'), 'taken': e and e.get('taken')})
    before = [r for r in rows if det is None or (r['publish_ms'] is not None and r['publish_ms'] <= (det - tf) * 1000)]
    matched = [r for r in rows if r['class'] != 'pre_match']
    return {'publishes_until_detect': before[:12],
            'first_matched_publish_delivered': None if not matched else matched[0]['class'] == 'received',
            'pre_match': sum(r['class'] == 'pre_match' for r in before),
            'not_received': sum(r['class'] == 'not_received' for r in before),
            'received_delayed': sum(r['class'] == 'received' and r['delay_ms'] > LATE_MS for r in before),
            'delay_ms_max': max((r['delay_ms'] for r in before if r['delay_ms'] is not None), default=None)} if pubs else None


def probe_use(original, second, net, tf, latch):
    """프로브 응답이 어느 보고기의 것이었고, 수락됐고, 감시기 평가에 쓰였는가. 응답자는 t2_mono_ns로 대조한다."""
    who = {x['t2_mono_ns']: name for name, log in (('original', original), ('second', second)) for x in log if x['stage'] == 'probe_reply'}
    rx = [e for e in net if e.get('event') == 'trace_probe_rx']
    if not rx or not any(v == 'second' for v in who.values()):
        return None
    used = {e.get('seq'): e for e in net if e.get('event') == 'trace_probe_used' and not e.get('latched')}
    before = [e for e in rx if e['t_wall'] >= tf and (latch is None or e['t_wall'] < latch)]
    mine = [e for e in before if who.get(e.get('t2_mono_ns')) == 'second']
    acc = [e for e in mine if e.get('accepted')]
    hit = [used[e['seq']] for e in acc if e['seq'] in used]
    width = lambda u: None if u.get('bound_lo_ns') is None or u.get('bound_hi_ns') is None else round((u['bound_lo_ns'] + u['bound_hi_ns']) / 2e6, 3)
    return {'second_replies_before_latch': len(mine), 'second_accepted_before_latch': len(acc),
            'second_used_in_evaluation': len(hit), 'first_second_reply_ms': ms(tf, mine[0]['t_wall']) if mine else None,
            'bound_mid_ms_when_second_used': [width(u) for u in hit][:6], 'ok_when_second_used': [u.get('ok') for u in hit][:6],
            'unknown_responder': sum(e.get('t2_mono_ns') not in who for e in before)}


def analyze(run):
    r = {'run': run.name, 'missing': []}
    m = re.match(r'[a-z0-9]+-p(\w+?)-(early|mid|late|steady)-r(\d+)', run.name)
    r.update(cond=m.group(1) if m else None, phase=m.group(2) if m else None, rep=int(m.group(3)) if m else None)
    xml = ''.join(lines(run / 'link_static_peers_net.xml'))
    a = re.search(r'<leaseAnnouncement><sec>(\d+)</sec><nanosec>(\d+)</nanosec>', xml)
    r['announce_ms'] = int(a.group(1)) * 1000 + int(a.group(2)) // 1000000 if a else 3000
    ev = [x.split(' ', 1) for x in lines(run / 'events.txt')]
    t_cmd = next((float(t) for t, c in ev if c.strip() == 'clock_second'), None)
    rows = []
    for x in lines(run / 'edge_out.csv'):
        if x.count(',') == 2:
            t, v, w = map(float, x.split(','))
            if abs(v) > 1e-4 or abs(w) > 1e-4:
                rows.append(t)
    net = jsonl(run / 'net_status.jsonl.events')
    original, second = traces(run / 'clock.log'), traces(run / 'clock_second.log')
    r['trace'] = bool(second or original)
    try:
        checks = {c['name']: c for c in json.loads((run / 'result.json').read_text())['checks']}
    except (OSError, ValueError, KeyError):
        checks = {}
        r['missing'].append('result')
    num = lambda name, key: next((int(v) for v in re.findall(r"'%s': (-?\d+)" % key, checks.get(name, {}).get('detail', ''))), None)
    off_det = num('detected_with_expected_reason', 'detect_ms')
    off_stop = num('final_wheel_zero_after_detection', 'last_nonzero_ms')
    r.update(official_detect_ms=off_det, official_stop_ms=off_stop,
             official_detect=checks.get('detected_with_expected_reason', {}).get('status'),
             official_stop=checks.get('final_wheel_zero_after_detection', {}).get('status'),
             other_fail=sorted(k for k, c in checks.items() if c['status'] != 'PASS'
                               and k not in ('detected_with_expected_reason', 'final_wheel_zero_after_detection')))
    after = lambda start, cond: next((e['t_wall'] for e in net if e.get('t_wall', 0) > start and cond(e)), None)
    is_det = lambda e: e.get('event') == 'clock_gate' and not e.get('ok')
    tf = None
    if t_cmd is not None:
        try:
            tf, r['ref'] = json.loads((run / 'inject_ref.json').read_text())['tf_wall'], 'official'
        except (OSError, ValueError, KeyError):
            d0 = after(t_cmd - 0.2, is_det)
            tf = None if d0 is None or off_det is None else d0 - off_det / 1000
            r['ref'] = None if tf is None else 'derived'
        if tf is None:
            r['missing'].append('ref')
    ra = next((json.loads(x)['archive'] for x in [''.join(lines(run / 'raw_evidence.json'))] if x), None)
    pcap = REPO / ra / '00_ipc/link.pcap' if ra else None
    central, info, periodic, spdp = (None, {}, [], [])
    if pcap and pcap.is_file():
        central, info, periodic, spdp = capture(pcap, tf)
    else:
        r['missing'].append('pcap')
    first_ok = next((e['t_wall'] for e in net if e.get('event') == 'clock_gate' and e.get('ok')), None)
    if tf is not None:
        det = after(tf, is_det)
        main_t = next((x['t_wall'] for x in second if x['stage'] == 'process_main'), None)
        matched = next((x['t_wall'] for x in second if x['stage'] == 'matched_health'), None)
        session = next((x.get('session') for x in second if x['stage'] == 'node_ready'), None)
        rx = after(tf, lambda e: e.get('event') == 'trace_health_first' and (session is None or e.get('session') == session))
        latch = after(tf, lambda e: e.get('event') == 'trace_monitor_latch')
        graph = after(tf, lambda e: e.get('event') == 'trace_graph' and e.get('topic') == '/edge/clock_health' and e.get('publishers', 0) >= 2)
        last = max((x for x in rows if tf < x <= tf + 10), default=None)
        disarm = next((d['t'] for d in jsonl(run / 'driver_topics.jsonl')
                       if d.get('topic') == 'gate' and d['t'] > tf and d['data'].get('armed') is not True), None)
        p, ann = info.get('participant'), info.get('announce')
        prev = max((x for x in periodic if p and x < p), default=None)
        gaps = [b - a for a, b in zip(periodic, periodic[1:])]
        r.update(prefix=info.get('prefix'), central_prefix=central.hex()[:8] if central else None,
                 announce_interval_ms=round(statistics.median(gaps) * 1000, 1) if len(gaps) >= 2 else None,
                 achieved_phase_ms=ms(prev, p), cmd_exec_ms=ms(tf, t_cmd),
                 A=ms(tf, main_t), B=ms(main_t, p), C=ms(p, ann), D=ms(ann, info.get('auth')), E=ms(info.get('auth'), info.get('secure')),
                 F=ms(info.get('secure'), matched), Fg=ms(info.get('secure'), graph), G=ms(matched, rx), H=ms(rx, latch), I=ms(latch, det),
                 J=ms(det, last), K=ms(det, disarm), detect_from_ref_ms=ms(tf, det), stop_from_ref_ms=ms(tf, last),
                 latch_via=next((e.get('via') for e in net if e.get('t_wall', 0) > tf and e.get('event') == 'trace_monitor_latch'), None),
                 valid=bool(det is not None and any(det - 0.5 <= x <= det for x in rows)))
        r['ref_mismatch_ms'] = None if off_det is None or r['detect_from_ref_ms'] is None else round(r['detect_from_ref_ms'] - off_det, 1)
        r['delivery'] = delivery(second, net, tf, det)
        r['probe'] = probe_use(original, second, net, tf, latch)
        r['tick_gap_ms_max'] = max((e['gap_ms'] for e in net if e.get('event') == 'trace_tick_gap' and tf <= e['t_wall'] <= (det or tf + 5)),
                                   default=0.0 if r['trace'] else None)
        r['missing'] += [k for k in 'A B C D E F Fg G H I J K official_detect_ms official_stop_ms achieved_phase_ms'.split()
                         if r.get(k) is None]
        # 정상 창: 첫 정상 판정 1 s 뒤부터(시작 준비 구간 제외) 주입 0.5 s 전까지
        window = None if first_ok is None else (max(first_ok + 1.0, tf - 10.0), tf - 0.5)
    else:
        window = None if len(rows) < 2 else (max(rows[0], (first_ok or rows[0]) + 1.0), rows[-1])
        r['valid'] = window is not None
    r['message_lost_events'] = sum(e.get('event') == 'trace_message_lost' for e in net) if r['trace'] else None
    r['message_lost_supported'] = next((e.get('supported') for e in net if e.get('event') == 'trace_lost_event'), None)
    off = sorted(e['t_wall'] - e['t_mono'] for e in net if 't_mono' in e)
    clock = []
    if off:
        r['wall_mono_spread_ms'] = round((off[-1] - off[0]) * 1000, 3)
        for d in jsonl(run / 'net_status.jsonl'):
            s = (d.get('adapter') or {}).get('clock_sync') or {}
            if s.get('bound_lo_ns') is not None:
                clock.append((d.get('t_mono', 0) + off[len(off) // 2], max(abs(s['bound_lo_ns']), abs(s['bound_hi_ns'])) / 1e6,
                              None if s.get('probe_rtt_ns') is None else s['probe_rtt_ns'] / 1e6))
        startup = [b for t, b, _ in clock if first_ok is not None and t <= first_ok + 1.0]
        r['clock_startup_bound_max_ms'] = round(max(startup), 3) if startup else None
    if window and window[1] > window[0]:
        lo, hi = window
        dur = hi - lo
        cpu = [float(x.split(',')[1]) for x in lines(run / 'host_resources.csv')[1:] if lo <= float(x.split(',')[0]) <= hi]
        r.update(window_s=round(dur, 1), cpu_mean=round(statistics.mean(cpu), 1) if cpu else None, cpu_max=max(cpu, default=None))
        wire = [(s, n) for t, s, n in frames(pcap) if lo <= t <= hi] if pcap and pcap.is_file() else []
        for name, src in (('edge', EDGE), ('central', CENTRAL)):
            r[name + '_wire_kB_s'] = round(sum(n for s, n in wire if s == src) / dur / 1000, 1) if wire else None
            mine = [n for t, s, n in spdp if s == src and lo <= t <= hi]
            r[name + '_spdp_pkt_s'] = round(len(mine) / dur, 1) if spdp else None
            r[name + '_spdp_kB_s'] = round(sum(mine) / dur / 1000, 2) if spdp else None
        age = [(float(p[1]), float(p[2])) for p in (x.split(',') for x in lines(run / 'age_log.csv')) if p[0] == 'ldc' and lo <= float(p[1]) <= hi]
        v = [a_ for _, a_ in age]
        stamps = sorted(t for t, _ in age)
        r.update(depth_n=len(v), depth_rate_hz=round(len(v) / dur, 2), depth_age_p50=pct(v, .5), depth_age_p95=pct(v, .95),
                 depth_age_max=max(v, default=None),
                 depth_gap_ms_max=ms(0, max((b - a for a, b in zip(stamps, stamps[1:])), default=None)))
        bound = [b for t, b, _ in clock if lo <= t <= hi]
        rtt = [x for t, _, x in clock if lo <= t <= hi and x is not None]
        r.update(clock_bound_p95_ms=pct(bound, .95), clock_bound_max_ms=max(bound, default=None),
                 probe_rtt_p50_ms=pct(rtt, .5), probe_rtt_max_ms=max(rtt, default=None))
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
    print('판정 계수는 공식 점검값(result.json)이다. 감지·정지 값도 공식값이다.')
    print('announce phase trace n valid | detect min/med/max | stop max | FAIL detect/stop/other | wait C min/med/max | '
          'first_pub_lost not_recv delayed | second_used | cpu central_kB/s depth_p95 bound_max')
    for key in sorted(cells, key=str):
        g = cells[key]
        col = lambda k: [r[k] for r in g if r.get(k) is not None]
        stat = lambda x: '-' if not x else '%.0f/%.0f/%.0f' % (min(x), statistics.median(x), max(x))
        d = [r['delivery'] for r in g if r.get('delivery')]
        pr = [r['probe'] for r in g if r.get('probe')]
        avg = lambda k: '-' if not col(k) else '%.2f' % statistics.mean(col(k))
        print('%-8s %-6s %-5s %d %d | %s | %s | %d/%d/%d | %s | %s %s %s | %s | %s %s %s %s' % (
            key[0], key[1], key[2], len(g), sum(bool(r.get('valid')) for r in g), stat(col('official_detect_ms')),
            max(col('official_stop_ms'), default='-'), sum(r.get('official_detect') == 'FAIL' for r in g),
            sum(r.get('official_stop') == 'FAIL' for r in g), sum(bool(r.get('other_fail')) for r in g), stat(col('C')),
            '-' if not d else sum(x['first_matched_publish_delivered'] is False for x in d),
            '-' if not d else sum(x['not_received'] for x in d), '-' if not d else sum(x['received_delayed'] for x in d),
            '-' if not pr else '%d/%d' % (sum(x['second_used_in_evaluation'] > 0 for x in pr), len(pr)),
            avg('cpu_mean'), avg('central_wire_kB_s'), avg('depth_age_p95'), avg('clock_bound_max_ms')))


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
