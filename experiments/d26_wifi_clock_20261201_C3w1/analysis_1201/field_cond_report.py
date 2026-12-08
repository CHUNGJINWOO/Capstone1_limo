#!/usr/bin/env python3
"""실차 통신 조건 1개의 결과를 'Edge가 살아 있던 구간'만 골라 요약한다(읽기 전용).
사용(ROS source 뒤): field_cond_report.py <Central 기록 폴더> <실행 폴더(meta·ping)> <Edge 정지 epoch 초>
학습 메모: Edge가 꺼진 뒤의 시간을 섞으면 게이트·수신율이 나빠 보이므로, Central 쪽은 probe 번호가 마지막으로 바뀐 줄까지,
ping·bag은 정지 시각 전까지만 센다. 나이 = 노트북 수신 시각 − LIMO stamp(두 시계 차이 수 ms 포함).
"""
import json
import re
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

O, R, STOP = sys.argv[1], sys.argv[2], float(sys.argv[3])
rows = [json.loads(x) for x in open(O + '/net_status.jsonl') if x.startswith('{')]
seqs = [((r['adapter']['clock_sync'] or {}).get('hb') or {}).get('probe_seq') for r in rows]
last = max(i for i in range(1, len(rows)) if seqs[i] != seqs[i - 1])
first = next(i for i, s in enumerate(seqs) if s is not None)
use = rows[first:last + 1]
ok = [bool((r['adapter']['clock_sync'] or {}).get('ok')) for r in use]
seen, worst, sh, shl, reasons = set(), [], [], 0, {}
for r in use:
    cs = r['adapter']['clock_sync'] or {}
    hb = cs.get('hb') or {}
    reasons[cs.get('reason')] = reasons.get(cs.get('reason'), 0) + 1
    s = hb.get('shadow')
    if s:
        sh.append(bool(s.get('ok')))
        shl = max(shl, s.get('latch_count') or 0)
    k = hb.get('probe_seq')
    if k is not None and k not in seen and hb.get('bound_lo_ns') is not None:
        seen.add(k)
        worst.append(max(abs(hb['bound_lo_ns']), abs(hb['bound_hi_ns'])) / 1e6)
dur = use[-1]['t_mono'] - use[0]['t_mono']
streak = run = 0.0
start = None
for r, x in zip(use, ok):
    if x and start is None:
        start = r['t_mono']
    if x:
        streak = max(streak, r['t_mono'] - start)
    else:
        start = None
out = {'edge_alive_s': round(dur, 1), 'gate_open_share': round(float(np.mean(ok)), 4), 'gate_longest_s': round(streak, 1),
       'probes': len(worst), 'probe_over_20ms_share': round(float(np.mean([w > 20 for w in worst])), 3) if worst else None,
       'probe_bound_ms_p50_p90': [round(float(np.percentile(worst, p)), 1) for p in (50, 90)] if worst else None,
       'shadow_ok_share': round(float(np.mean(sh)), 3) if sh else None, 'shadow_latch_count': shl,
       'top_reasons': sorted(reasons.items(), key=lambda kv: -kv[1])[:4]}
png = [(float(m.group(1)), float(m.group(2))) for m in re.finditer(r'\[(\d+\.\d+)\].*time=([\d.]+) ms', open(R + '/ping_lan.txt').read())]
t = [v for ts, v in png if ts <= STOP]
if t:
    out['ping_lan_ms_p50_p90_p99'] = [round(float(np.percentile(t, p)), 1) for p in (50, 90, 99)]
    out['ping_over_40ms_share'] = round(float(np.mean([v > 40 for v in t])), 3)
    out['ping_n'] = len(t)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=O + '/unverified_bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {x.name: get_message(x.type) for x in r.get_all_topics_and_types()}
got = {}
while r.has_next():
    topic, data, ts = r.read_next()
    if ts / 1e9 > STOP or topic.endswith('gate_state') or topic.endswith('tf_static'):
        continue
    m = deserialize_message(data, types[topic])
    h = getattr(m, 'header', None) or (m.transforms[0].header if hasattr(m, 'transforms') and m.transforms else None)
    got.setdefault(topic, []).append((ts / 1e9, None if h is None else (ts - (h.stamp.sec * 10**9 + h.stamp.nanosec)) / 1e6))
tp = {}
for topic, v in got.items():
    span = v[-1][0] - v[0][0]
    ages = [a for _, a in v if a is not None]
    gaps = np.diff([x for x, _ in v])
    tp[topic.replace('/unverified', '')] = {'hz': round((len(v) - 1) / span, 1) if span else None, 'n': len(v),
                                           'age_ms_p50_p99_max': [round(float(np.percentile(ages, p)), 0) for p in (50, 99, 100)] if ages else None,
                                           'max_gap_s': round(float(gaps.max()), 2) if len(gaps) else None}
out['topics'] = tp
u = lambda f: [int(x) for x in re.findall(r'\d+', open(R + '/' + f).read())]
b, a = u('udp_before.txt'), u('udp_after.txt')
out['laptop_udp_rcvbuf_errors_delta_whole_window'] = a[1] - b[1]
lb, la = open(R + '/limo_before.txt').read().split(), open(R + '/limo_after.txt').read().split()
out['limo_tx_mbit_s_over_alive'] = round((int(la[0]) - int(lb[0])) * 8 / 1e6 / max(1.0, STOP - float(lb[1])), 1)
print(json.dumps(out, ensure_ascii=False))
open(R + '/report.json', 'x').write(json.dumps(out, ensure_ascii=False, indent=1))
