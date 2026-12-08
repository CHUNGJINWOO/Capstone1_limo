"""linkobs 실행의 시계 판정 지표. 사용: link_report.py <출력.json> <run_id>...

참 오프셋: 한 PC의 합성 시계(편향 0)이므로 θ = 0. 상한 이탈 = 감시기 구간 [lo,hi]가 0을 놓침(허용 50 µs).
probes = 구간이 갱신된 서로 다른 최신 프로브 번호 수. 시간 기준은 net_status의 t_mono(첫 기록 = 0)."""
import collections
import json
import sys
from pathlib import Path

RUNS = Path(__file__).resolve().parents[1] / 'runs'
TOL = 50_000


def pct(v, p):
    return round(v[min(len(v) - 1, int(len(v) * p))], 2) if v else None


def one(run):
    d = RUNS / run
    r = {'run': run}
    rows = [json.loads(x) for x in open(d / 'net_status.jsonl')]
    t0 = rows[0]['t_mono']
    r['duration_s'] = round(rows[-1]['t_mono'] - t0, 1)
    rtt, half, worst, reasons = {}, [], [], collections.Counter()
    ok = escapes = bounded = 0
    first_ok = latched = None
    for x in rows:
        c = x['adapter']['clock_sync']
        t = x['t_mono'] - t0
        ok += bool(c['ok'])
        if c['ok'] and first_ok is None:
            first_ok = round(t, 2)
        if c.get('net_latched') and latched is None:
            latched = (round(t, 2), c['net_latched'])
        if not c['ok']:
            reasons[c['reason']] += 1
        if c.get('probe_rtt_ns') is not None and c.get('probe_seq') is not None:
            rtt[c['probe_seq']] = c['probe_rtt_ns'] / 1e6
        if c.get('bound_lo_ns') is not None:
            lo, hi = c['bound_lo_ns'], c['bound_hi_ns']
            bounded += 1
            escapes += lo > TOL or hi < -TOL
            half.append((hi - lo) / 2e6)
        if c.get('worst_abs_error_ns') is not None:
            worst.append(c['worst_abs_error_ns'] / 1e6)
    v = sorted(rtt.values())
    r.update(rows=len(rows), probes=len(v), rtt_p50=pct(v, .5), rtt_p95=pct(v, .95), rtt_p99=pct(v, .99), rtt_max=v and round(v[-1], 2),
             first_ok_s=first_ok, ok_ratio=round(ok / len(rows), 3),
             ok_ratio_after_first=None if first_ok is None else round(ok / sum(1 for x in rows if x['t_mono'] - t0 >= first_ok - 1e-6), 3),
             latched=latched, block_reasons=reasons.most_common(3), bound_rows=bounded, bound_escapes=escapes,
             half_width_ms_p50=pct(sorted(half), .5), half_width_ms_p95=pct(sorted(half), .95),
             worst_ms_p50=pct(sorted(worst), .5), worst_ms_max=worst and round(max(worst), 2),
             rejects=rows[-1]['adapter']['clock_sync'].get('rejects'))
    try:
        h = json.load(open(d / 'host_summary.json'))
        r.update(cpu_mean=h['cpu_pct']['mean'], cpu_max=h['cpu_pct']['max'], mem_mib=h['mem_used_mib']['mean'], gpu_max=h['gpu_pct']['max'],
                 vram_mib=h['vram_mib']['max'], contended=h['contended'])
    except (OSError, KeyError, ValueError):
        r['host'] = 'n/a'
    try:
        for line in open(d / 'resources.txt'):
            p = line.split()
            if p[:2] == ['proc', 'net']:
                r['net_cpu_s'], r['net_elapsed_s'] = int(p[2]), int(p[3])
            if p[0] == 'dev' and p[2].startswith('veth'):          # rx_bytes = 상대가 보낸 것 중 도착분
                key = 'mbit_e2c' if p[1] == 'netc' else 'mbit_c2e'
                r[key] = round(int(p[4]) * 8 / 1e6 / max(1, r.get('net_elapsed_s') or r['duration_s']), 2)
    except (OSError, ValueError, IndexError):
        pass
    try:
        r['scenario_checks'] = json.load(open(d / 'result.json'))['summary']
    except (OSError, ValueError, KeyError):
        r['scenario_checks'] = None
    return r


if __name__ == '__main__':
    out = []
    for run in sys.argv[2:]:
        try:
            out.append(one(run))
        except (OSError, ValueError, KeyError, IndexError) as e:
            out.append({'run': run, 'invalid': '%s: %s' % (type(e).__name__, e)})
        print(json.dumps(out[-1], ensure_ascii=False), flush=True)
    json.dump(out, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)
