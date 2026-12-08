"""실행별 시계 판정 요약: 프로브 왕복 p50/p99/최대, 최악 오차 상한 최대, 전이 순서(첫 5개), 호스트 경합."""
import json
import sys

for run in sys.argv[1:]:
    d = 'runs/' + run
    rtt, worst, seen = [], [], None
    try:
        for x in open(d + '/net_status.jsonl'):
            c = json.loads(x)['adapter'].get('clock_sync') or {}
            v = c.get('probe_rtt_ns')
            if v is not None and v != seen:
                rtt.append(v / 1e6)
                seen = v
            if c.get('worst_abs_error_ns') is not None:
                worst.append(c['worst_abs_error_ns'] / 1e6)
        ev = [json.loads(x) for x in open(d + '/net_status.jsonl.events')]
        h = json.load(open(d + '/host_summary.json'))
        t0 = ev[0]['t_mono'] if ev else 0
        rtt.sort()
        n = len(rtt)
        print(run, 'probes', n, 'rtt_ms p50/p99/max', n and (round(rtt[n // 2], 1), round(rtt[int(n * .99)], 1), round(rtt[-1], 1)),
              'worst_max_ms', round(max(worst), 1) if worst else None, 'contended', h['contended'])
        print('    ', [(round(e['t_mono'] - t0, 1), e.get('ok'), e['reason']) for e in ev][:7])
    except (OSError, ValueError, KeyError) as e:
        print(run, 'n/a', type(e).__name__)
