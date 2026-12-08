#!/usr/bin/env python3
"""[Claude-06] LIMO 부하 시험 기록(노트북 사본, 읽기만)의 패키지 온도·throttle 계수·부하·주파수 분석. LIMO 접속 없음. 사용: python3 -I analyze_temp.py"""
import json, os
from pathlib import Path
import numpy as np
R = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs')
q = lambda a, p: float(np.percentile(a, p))


def lines(p):
    for l in open(p):
        try:
            yield json.loads(l)
        except ValueError:
            continue


for p in (R / '20261201_field_onboard_l01/l01/samples.jsonl', R / '20261202_field_onboard_l02/l02/samples.jsonl'):
    ev = list(lines(p)); s = [e for e in ev if e.get('event') == 's']
    print('== %s: 1 Hz 표본 %d' % (p.parts[-3], len(s)))
    for e in ev:
        if e.get('event') not in ('s', 'group_start', 'start'):
            print('   사건', {k: (str(v)[:150]) for k, v in e.items() if k != 'env'})
    groups = []
    for e in s:
        if not groups or groups[-1][0] != e['group']:
            groups.append((e['group'], []))
        groups[-1][1].append(e)
    for g, v in groups:
        T = np.array([e['temps']['x86_pkg_temp'] for e in v]); A = np.array([e['temps'].get('acpitz', np.nan) for e in v])
        cpu = np.array([e['cpu']['cpu'] for e in v]); mx = np.array([max(x for k, x in e['cpu'].items() if k != 'cpu') for e in v])
        f = np.array([e['freq_khz'] for e in v]) / 1e6; th = [e['throttle'] for e in v]
        hot = T >= 85; runs = []
        n = 0
        for h in hot:
            n = n + 1 if h else (runs.append(n) if n else None) or 0
        if n: runs.append(n)
        print('   %-9s %4d s | pkg °C 중앙 %.0f p90 %.0f p99 %.0f 최대 %.0f | ≥85 표본 %d(%.1f%%), 연속 최대 %d s | acpitz 처음→끝 %.0f→%.0f | CPU%% 중앙 %.0f p99 %.0f, 가장 바쁜 코어 중앙 %.0f | 최고 코어 GHz 중앙 %.2f | throttle %s→%s' % (
            g, len(v), np.median(T), q(T, 90), q(T, 99), T.max(), hot.sum(), 100 * hot.mean(), max(runs or [0]), A[0], A[-1], np.median(cpu), q(cpu, 99), np.median(mx),
            np.median(f.max(1)), th[0], th[-1]))
    T = np.array([e['temps']['x86_pkg_temp'] for e in s]); d = np.diff(T)
    cpu = np.array([e['cpu']['cpu'] for e in s]); fm = np.array([max(e['freq_khz']) for e in s]) / 1e6
    print('   전체: 1 s 사이 온도 변화 |Δ| p50 %.0f p99 %.0f 최대 %.0f °C | 상관계수 pkg-CPU%% %.2f, pkg-최고GHz %.2f | ≥85 표본의 CPU%% 중앙 %s (그 밖 %.0f), 최고GHz 중앙 %s (그 밖 %.2f)' % (
        np.median(np.abs(d)), q(np.abs(d), 99), np.abs(d).max(), np.corrcoef(T, cpu)[0, 1], np.corrcoef(T, fm)[0, 1],
        None if not (T >= 85).any() else np.median(cpu[T >= 85]), np.median(cpu[T < 85]), None if not (T >= 85).any() else round(float(np.median(fm[T >= 85])), 2), np.median(fm[T < 85])))
    procs = {}
    for e in s:
        for k, v in e.get('proc_cpu_rss', {}).items():
            procs.setdefault(k, []).append(v[0])
    top = sorted(((np.median(v), q(v, 95), k) for k, v in procs.items()), reverse=True)[:8]
    print('   프로세스 CPU%(1코어=100) 중앙/p95: ' + ', '.join('%s %.0f/%.0f' % (k, a, b) for a, b, k in top))

for p in sorted(R.glob('2026120*field_power*/**/power_*.jsonl')) + sorted(R.glob('*onboard*/power_*.jsonl')):
    s = [e for e in lines(p) if 't' in e and 'temp' in e]
    if len(s) < 10:
        continue
    T = np.array([int(e['temp'].get('x86_pkg_temp', 'nan')) / 1000 for e in s]); t = np.array([e['t'] for e in s]); th = [e.get('throttle') for e in s]
    hot = T >= 85; spans = []; i = 0
    while i < len(T):
        if hot[i]:
            j = i
            while j + 1 < len(T) and hot[j + 1]:
                j += 1
            spans.append(t[j] - t[i]); i = j + 1
        else:
            i += 1
    d = np.abs(np.diff(T))
    print('== %s: %d 표본, 간격 중앙 %.2f s, %.0f s | pkg 중앙 %.0f p99 %.0f 최대 %.0f | ≥85 구간 %d개, 길이 중앙 %.1f 최대 %.1f s | 표본 간 |Δ| 최대 %.0f °C | throttle %s→%s' % (
        p.name + ' (' + p.parts[-2] + ')', len(s), np.median(np.diff(t)), t[-1] - t[0], np.median(T), q(T, 99), T.max(), len(spans), np.median(spans) if spans else 0, max(spans or [0]), d.max(), th[0], th[-1]))
