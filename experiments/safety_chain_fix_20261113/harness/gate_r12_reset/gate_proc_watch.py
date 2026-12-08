"""DIAGNOSTIC (no code inside the Gate): watch the Gate process from OUTSIDE via /proc while E2E runs (2026-11-21).

usage: python3 gate_proc_watch.py <dir to scan for */stack/pgnames or */*/stack/pgnames> <out.jsonl> [--period 0.02]
Every period: for the Gate process of each harness-owned stack (owned_proc: never a machine-wide pgrep), read every thread's
/proc/<pid>/task/<tid>/stat (state R/S/D/T, utime+stime) and schedstat (run_delay). Rows are written only for anomalies:
  - this sampler itself was late (> 3 x period: the host stalled everyone, not only the Gate),
  - a thread's run_delay grew > 20 ms in one period (runnable but not scheduled = OS/CPU contention),
  - a thread is in D (uninterruptible: blocking I/O, e.g. a log write) or T (stopped) state,
  - the main thread consumed > 50 ms CPU in one period (a long callback holding the executor/GIL),
plus a heartbeat row every second. Afterwards, Gate FAIL-SAFE log timestamps are joined with these rows (analyse step in the report).
"""
import json, os, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'fleet_control' / 'tests' / 'mode_e2e'))
from owned_proc import owned_pid      # noqa: E402

root, out = Path(sys.argv[1]), open(sys.argv[2], 'x', buffering=1)
PERIOD = float(sys.argv[sys.argv.index('--period') + 1]) if '--period' in sys.argv else 0.02
HZ = os.sysconf('SC_CLK_TCK')


def threads(pid):
    res = {}
    for tid in os.listdir(f'/proc/{pid}/task'):
        try:
            st = open(f'/proc/{pid}/task/{tid}/stat').read(); rp = st.rindex(')'); f = st[rp + 2:].split()
            sch = open(f'/proc/{pid}/task/{tid}/schedstat').read().split()
            res[tid] = (f[0], (int(f[11]) + int(f[12])) * 1000 // HZ, int(sch[1]) // 1_000_000)   # state, cpu ms, run_delay ms
        except (OSError, ValueError, IndexError):
            pass
    return res


gates, prev, last_hb, t_prev = {}, {}, 0.0, time.monotonic()
while True:
    now = time.monotonic()
    if now - last_hb > 1.0 or not gates:
        for pg in list(root.glob('*/stack/pgnames')) + list(root.glob('*/*/stack/pgnames')):
            run = pg.parent
            if run not in gates or not os.path.exists(f'/proc/{gates[run]}'):
                try: gates[run] = owned_pid(run, r'stall_detector_node\.py', ['stack'])
                except Exception: gates.pop(run, None)
    late = now - t_prev > 3 * PERIOD
    for run, pid in list(gates.items()):
        try: cur = threads(pid)
        except FileNotFoundError: gates.pop(run, None); continue
        p = prev.get(pid, {})
        events = []
        for tid, (state, cpu, rd) in cur.items():
            if tid in p:
                d_rd, d_cpu = rd - p[tid][2], cpu - p[tid][1]
                if d_rd > 20: events.append({'tid': tid, 'run_delay_ms': d_rd})
                if state in 'DT': events.append({'tid': tid, 'state': state})
                if tid == str(pid) and d_cpu > 50: events.append({'tid': tid, 'main_cpu_ms': d_cpu})
        if events or late:
            out.write(json.dumps({'w': round(time.time(), 4), 'm': time.monotonic_ns(), 'run': run.parent.name + '/' + run.name, 'pid': pid,
                                  'sampler_gap_ms': round((now - t_prev) * 1000, 1), 'events': events[:8]}) + '\n')
        prev[pid] = cur
    if now - last_hb > 1.0:
        out.write(json.dumps({'w': round(time.time(), 4), 'hb': {str(r.parent.name + '/' + r.name): p for r, p in gates.items()}}) + '\n'); last_hb = now
    t_prev = now
    time.sleep(max(0.0, PERIOD - (time.monotonic() - now)))
