#!/usr/bin/env python3
"""추적 파일(source received start end moving vx wz, ns)을 구간별 지연으로 나눈다. 사용: analyze_trace.py <실행 폴더>...
학습 메모: 나이가 큰 표본에서 어느 구간이 큰지를 보면 원인 위치(DDS 전달 / 실행기 대기 / 콜백·UART / 발행 주기)가 갈린다."""
import json
import statistics
import sys
from pathlib import Path


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


for run in sys.argv[1:]:
    f = Path(run) / 'cmd_trace.txt'
    rows = [[float(x) for x in ln.split()] for ln in f.read_text().splitlines() if len(ln.split()) == 7] if f.exists() else []
    if len(rows) < 10:
        print(json.dumps(dict(run=Path(run).name, error='추적 표본 부족', n=len(rows))))
        continue
    out = dict(run=Path(run).name, n=len(rows), received_ts_zero=sum(r[1] == 0 for r in rows))
    seg = dict(transport_ms=[(r[1] - r[0]) / 1e6 for r in rows if r[1] > 0], queue_ms=[(r[2] - r[1]) / 1e6 for r in rows if r[1] > 0],
               callback_ms=[(r[3] - r[2]) / 1e6 for r in rows], age_ms=[(r[2] - r[0]) / 1e6 for r in rows],
               source_gap_ms=[(b[0] - a[0]) / 1e6 for a, b in zip(rows, rows[1:])],
               start_gap_ms=[(b[2] - a[2]) / 1e6 for a, b in zip(rows, rows[1:])])
    for k, v in seg.items():
        if v:
            out[k] = dict(med=round(statistics.median(v), 2), p95=round(pct(v, .95), 2), max=round(max(v), 1))
    old = [r for r in rows if (r[2] - r[0]) > 100e6]
    out['old_n'] = len(old)
    if old:
        out['old_transport_med_ms'] = round(statistics.median((r[1] - r[0]) / 1e6 for r in old), 1)
        out['old_queue_med_ms'] = round(statistics.median((r[2] - r[1]) / 1e6 for r in old), 1)
    print(json.dumps(out))
