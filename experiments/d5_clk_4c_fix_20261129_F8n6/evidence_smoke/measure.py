"""[읽기 전용 측정] smoke 실행 폴더에서 시작 시간·바퀴 기록 간격·구동 차단·장애 반응의 수치를 뽑는다. 판정은 게이트가 한다.

사용: measure.py <실행 폴더>...   후보·분석 도구의 해시에 들어가지 않는 관측 도구다. 파일을 바꾸지 않는다.
"""
import json
import re
import statistics
import sys
from pathlib import Path


def lines(path):
    try:
        return [json.loads(x) for x in path.read_text().splitlines() if x.strip()]
    except OSError:
        return []


def ms(a, b):
    return None if a is None or b is None else round((a - b) * 1000, 1)


def gaps(rows):
    g = sorted(b[0] - a[0] for a, b in zip(rows, rows[1:]))
    if not g:
        return None
    q = lambda p: round(g[min(len(g) - 1, int(p * len(g)))] * 1000, 1)
    return {'rows': len(rows), 'median_ms': q(0.5), 'p99_ms': q(0.99), 'p999_ms': q(0.999), 'max_ms': round(g[-1] * 1000, 1),
            'over_200ms': sum(x > 0.2 for x in g)}


for arg in sys.argv[1:]:
    run = Path(arg)
    out = {'run': run.name}
    ev = lines(run / 'net_status.jsonl.events')
    of = lambda n: [e for e in ev if e.get('event') == n]
    rows = []
    try:
        rows = [tuple(map(float, x.split(','))) for x in (run / 'edge_out.csv').read_text().split() if x.count(',') == 2]
    except OSError:
        pass
    nonzero = [t for t, v, w in rows if abs(v) > 1e-4 or abs(w) > 1e-4]
    topics = lines(run / 'driver_topics.jsonl')
    gate = [(d['t'], d['data']) for d in topics if d.get('topic') == 'gate']
    beat = next(iter(of('clock_channel_first_heartbeat')), None)
    opened = next(iter(of('clock_channel_open')), None)
    ok = next((e for e in of('clock_gate') if e.get('ok')), None)
    armed = next((t for t, d in gate if d.get('armed')), None)
    net = (run / 'net.log').read_text(errors='replace') if (run / 'net.log').exists() else ''
    started = re.search(r'clock_pair: started .* t_wall=([0-9.]+) t_mono=([0-9.]+)', net)
    first_move = nonzero[0] if nonzero else None
    out['startup'] = {
        'since_open_ms': beat and beat.get('since_open_ms'), 'rx_since_open_ms': beat and beat.get('rx_since_open_ms'),
        'since_launch_ms': beat and started and round((beat['t_mono'] - float(started.group(2))) * 1000, 1),
        'open_since_launch_ms': opened and started and round((opened['t_mono'] - float(started.group(2))) * 1000, 1),
        'first_clock_ok_after_beat_ms': ms(ok and ok['t_wall'], beat and beat['t_wall']),
        'first_armed_after_beat_ms': ms(armed, beat and beat['t_wall']), 'first_nonzero_after_beat_ms': ms(first_move, beat and beat['t_wall']),
        'nonzero_before_first_beat': None if beat is None else sum(t < beat['t_wall'] for t in nonzero),
        'nonzero_before_first_clock_ok': None if ok is None else sum(t < ok['t_wall'] for t in nonzero),
        'armed_before_first_clock_ok': None if ok is None else sum(bool(d.get('armed')) for t, d in gate if t < ok['t_wall']),
        'wheel_rows_before_first_beat': None if beat is None else sum(t < beat['t_wall'] for t, _, _ in rows),
        'first_wheel_row_after_beat_ms': ms(rows[0][0] if rows else None, beat and beat['t_wall']),
    }
    out['wheel_gaps_all'] = gaps(rows)
    used = of('trace_probe_used')
    status = lines(run / 'net_status.jsonl')
    sync = [(d.get('adapter') or {}).get('clock_sync') or {} for d in status]
    out['evidence'] = {
        'health_accepted': sum(bool(e.get('accepted')) for e in of('trace_health_rx')), 'health_rx': len(of('trace_health_rx')),
        'probe_accepted': sum(bool(e.get('accepted')) for e in of('trace_probe_rx')), 'probe_rx': len(of('trace_probe_rx')),
        'monitor_used_ok': sum(bool(e.get('ok')) for e in used), 'monitor_used': len(used),
        'status_ok_samples': sum(bool(s.get('ok')) for s in sync), 'status_samples': len(sync),
        'distinct_probe_seq_ok': len({s.get('probe_seq') for s in sync if s.get('ok') and s.get('probe_seq') is not None}),
        'max_worst_abs_error_ns_ok': max((s.get('worst_abs_error_ns') or 0 for s in sync if s.get('ok')), default=None),
        'max_ipc_delay_ms': max((round((e['proc_mono'] - e['enter_mono']) * 1000, 2) for e in of('trace_health_rx') + of('trace_probe_rx')
                                 if e.get('proc_mono') is not None), default=None),
        'last_channel': next((s.get('channel') for s in reversed(sync) if s.get('channel')), None),
        'last_rejects': next((s.get('rejects') for s in reversed(sync) if s.get('rejects') is not None), None),
        'clock_gate': [(e.get('ok'), e.get('reason')) for e in of('clock_gate')],
        'channel_faults': [(e.get('reason'), e.get('detail')) for e in of('clock_channel_fault')],
    }
    try:
        tf = json.loads((run / 'inject_ref.json').read_text())['tf_wall']
    except (OSError, ValueError, KeyError):
        tf = None
    if tf is not None:
        det = next((e for e in of('clock_gate') if not e.get('ok') and e['t_wall'] >= tf), None)
        fault = next((e for e in of('clock_channel_fault') if e['t_wall'] >= tf), None)
        last = max((t for t in nonzero if t >= tf), default=tf)
        disarm = next((t for t, d in gate if t >= tf and not d.get('armed')), None)
        zeros = [t for t, v, w in rows if t > last]
        after = [s for d, s in zip(status, sync) if fault and d.get('t_mono', 0) > fault.get('fault_mono_ns', 0) / 1e9]
        out['fault'] = {
            'detect_ms': ms(det and det['t_wall'], tf), 'reason': det and det.get('reason'), 'last_nonzero_ms': ms(last, tf),
            'last_nonzero_after_detect_ms': ms(last, det and det['t_wall']), 'zero_rows_after_last_nonzero': len(zeros),
            'observed_until_ms': ms(rows[-1][0] if rows else None, tf), 'gate_disarm_ms': ms(disarm, tf),
            'wheel_gaps_window': gaps([r for r in rows if tf - 0.5 <= r[0] <= tf + 1.8]),
            'status_after_fault': {'samples': len(after), 'any_ok': any(s.get('ok') for s in after),
                                   'offsets': sorted({str(s.get('offset_ns')) for s in after})[:3],
                                   'net_latched': sorted({str(s.get('net_latched')) for s in after})},
            'invalidation': sorted({str(d.get('last_invalidation')) for t, d in gate if t >= tf}),
            'armed_after_disarm': sum(bool(d.get('armed')) for t, d in gate if disarm and t > disarm),
        }
    for name in ('fd_audit.json',):
        if (run / name).exists():
            out[name] = json.loads((run / name).read_text())
    watch = run.parent / (run.name + '.libwatch.json')
    if watch.exists():
        w = json.loads(watch.read_text())
        out['libraries'] = {'pass': w.get('pass'), 'roles': w.get('roles_seen'),
                            'versions': sorted({'%s %s' % (i.get('package'), i.get('version')) for p, i in w.get('libraries', {}).items()
                                                if 'rtps' in p or 'rmw_fastrtps' in p})}
    ingest = (run / 'ingest.log').read_text(errors='replace') if (run / 'ingest.log').exists() else ''
    out['ingest_identity_line'] = next((x for x in ingest.splitlines() if 'runtime identity' in x), None)
    print(json.dumps(out, ensure_ascii=False, indent=1, default=str))
