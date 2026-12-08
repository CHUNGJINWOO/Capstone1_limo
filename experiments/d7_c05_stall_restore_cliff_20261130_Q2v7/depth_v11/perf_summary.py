#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 실행 폴더의 성능 기록 요약(읽기만). 사용: python3 perf_summary.py runs/<id> [...]"""
import json
import re
import sys
from pathlib import Path


def stats(run):
    rows, cur = [], {}
    text = (run / 'gz_stats.txt').read_text(errors='replace') if (run / 'gz_stats.txt').is_file() else ''
    for block in re.split(r'(?m)^(?=sim_time \{)', text):
        t = {}
        for key in ('sim_time', 'real_time'):
            m = re.search(key + r' \{([^}]*)\}', block)
            if m:
                sec = re.search(r'(?<!n)sec: (\d+)', m.group(1))
                ns = re.search(r'nsec: (\d+)', m.group(1))
                t[key] = int(sec.group(1) if sec else 0) + int(ns.group(1) if ns else 0) * 1e-9
        if len(t) == 2:
            rows.append((t['sim_time'], t['real_time']))
    out = {'run': run.name}
    if len(rows) > 10:
        out['rtf_mean'] = round((rows[-1][0] - rows[0][0]) / (rows[-1][1] - rows[0][1]), 3)
        step = max(1, len(rows) // 60)
        win = [(b[0] - a[0]) / (b[1] - a[1]) for a, b in zip(rows[::step], rows[step::step]) if b[1] > a[1]]
        out['rtf_min_window'] = round(min(win), 3)
    res = (run / 'resources.log').read_text(errors='replace') if (run / 'resources.log').is_file() else ''
    cpu = [list(map(int, m.split()[1:9])) for m in re.findall(r'(?m)^(cpu .*)$', res)]
    if len(cpu) > 1:
        total, idle = sum(cpu[-1]) - sum(cpu[0]), (cpu[-1][3] + cpu[-1][4]) - (cpu[0][3] + cpu[0][4])
        out['host_cpu_busy_pct'] = round(100 * (1 - idle / total), 1)
    avail = [int(v) for v in re.findall(r'MemAvailable:\s+(\d+)', res)]
    if avail:
        out['mem_available_min_gib'] = round(min(avail) / 1048576, 2)
    gpu = [(int(a), int(b)) for a, b in re.findall(r'(?m)^gpu: (\d+), (\d+)', res)]
    if gpu:
        out['gpu_util_mean_pct'] = round(sum(g[0] for g in gpu) / len(gpu), 1)
        out['gpu_mem_max_mib'] = max(g[1] for g in gpu)
    proc = {}
    for pid, pcpu, rss, args in re.findall(r'(?m)^\s*(\d+)\s+([\d.]+)\s+(\d+)\s+(.*)$', res):
        name = next((k for k in ('ign gazebo', 'depth_obstacle_filter', 'depth_codec', 'central_ingress', 'sim_depth_adapter',
                                 'controller_server', 'planner_server', 'async_slam') if k in args), None)
        if name:
            if name == 'depth_codec':
                name += '_dec' if 'decompress' in args else '_enc'
            proc.setdefault(name, {})[pid] = (float(pcpu), int(rss))
    out['proc_cpu_pct_lifetime'] = {k: round(sum(v[0] for v in d.values()), 1) for k, d in proc.items()}
    sim = None
    for line in (run / 'edge.log').read_text(errors='replace').splitlines() if (run / 'edge.log').is_file() else []:
        if 'SIM_DEPTH ' in line:
            sim = json.loads(line.split('SIM_DEPTH ', 1)[1])
    if sim:
        out['sim_depth'] = sim
    env = (run / 'env.txt').read_text(errors='replace') if (run / 'env.txt').is_file() else ''
    out['render'] = sorted({l.split('GL_RENDERER', 1)[1].strip(' =') for l in env.splitlines() if 'GL_RENDERER' in l})
    return out


for a in sys.argv[1:]:
    print(json.dumps(stats(Path(a)), ensure_ascii=False))
