"""[Claude-05 분석, 읽기 전용] 저장 로그로 Real-Time Factor·센서 주기·시뮬 시간 정체·호스트 CPU/GPU 사용을 계산한다.

RTF = Δ(sim stamp) / Δ(수신 벽시각). edge_observer_a3의 scan.csv(벽시각, sim stamp)와 tf_odom.csv를 쓴다.
구간 RTF는 1 s(벽시각) 창, '정체'는 연속 scan 사이 벽시각 간격(10 Hz면 정상 ≈ 0.1/RTF s).
host_resources.csv는 guarded.sh(tools/host_resources.py)가 1 s마다 남긴 호스트 전체 값(프로세스별 값은 없음).
"""
import csv
import json
import sys

import numpy as np


def load(path, n):
    rows = []
    for line in open(path):
        p = line.strip().split(',')
        if len(p) >= n:
            rows.append([float(x) for x in p[:n]])
    return np.array(rows)


def pct(a, q):
    return None if len(a) == 0 else round(float(np.percentile(a, q)), 3)


def analyze(run):
    sc = load(f'{run}/scan.csv', 3)
    w, s = sc[:, 0], sc[:, 1]
    rtf_all = (s[-1] - s[0]) / (w[-1] - w[0])
    win = []
    i = 0
    while i < len(sc) - 1:
        j = np.searchsorted(w, w[i] + 1.0)
        if j >= len(sc):
            break
        win.append((s[j] - s[i]) / (w[j] - w[i]))
        i = j
    gaps = np.diff(w)
    sgap = np.diff(s)
    gt = load(f'{run}/gt.csv', 6)
    locked = load(f'{run}/locked.csv', 3)
    res = {'run': run.split('/')[-1], 'wall_s': round(float(w[-1] - w[0]), 1), 'sim_s': round(float(s[-1] - s[0]), 1),
           'rtf_overall': round(float(rtf_all), 3), 'rtf_1s_window': {'min': pct(win, 0), 'p1': pct(win, 1), 'p50': pct(win, 50), 'max': pct(win, 100)},
           'scan_wall_gap_s': {'p50': pct(gaps, 50), 'p99': pct(gaps, 99), 'max': pct(gaps, 100), 'over_0.2s': int((gaps > 0.2).sum())},
           'scan_sim_period_s': {'p50': pct(sgap, 50), 'max': pct(sgap, 100)},
           'scan_rate_wall_hz': round(float((len(sc) - 1) / (w[-1] - w[0])), 2),
           'gt_rate_wall_hz': round(float((len(gt) - 1) / (gt[-1, 0] - gt[0, 0])), 2),
           'locked_cmd_rate_wall_hz': round(float((len(locked) - 1) / (locked[-1, 0] - locked[0, 0])), 2)}
    try:
        rows = list(csv.DictReader(open(f'{run}/host_resources.csv')))
        col = lambda k: np.array([float(r[k]) for r in rows if r.get(k) not in (None, '')])
        res['host'] = {k: {'mean': round(float(col(k).mean()), 1), 'p95': pct(col(k), 95), 'max': pct(col(k), 100)} for k in
                       ('cpu_pct', 'core_max_pct', 'load1', 'gpu_pct', 'vram_mib', 'gpu_temp_c', 'gpu_power_w', 'mem_used_mib') if len(col(k))}
    except OSError:
        res['host'] = 'NOT_RECORDED'
    try:
        h = json.load(open(f'{run}/host_summary.json'))
        res['gpu_processes'] = [p.get('name') for p in h.get('gpu_processes_at_end', [])]
        res['cpus'] = h.get('cpus')
    except OSError:
        pass
    return res


if __name__ == '__main__':
    out = [analyze(r) for r in sys.argv[1:]]
    for o in out:
        print(json.dumps(o, ensure_ascii=False))
    json.dump(out, open('analysis_a3/out/perf.json', 'x'), ensure_ascii=False, indent=1)
