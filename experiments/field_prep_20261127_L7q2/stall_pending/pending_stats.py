#!/usr/bin/env python3
"""실차 rosbag 의 Safety Gate 상태(/stall_detector/status_json)에서 STALL_PENDING 구간을 모두 뽑아 길이·종료 상태를 센다(읽기 전용).

필요성: Watchdog·Agent 가 STALL_PENDING 을 얼마나 용인해야 하는지는 추측이 아니라 실차에서 관측된 지속 시간 분포로 정해야 한다.
알고리즘: 상태 메시지의 bag 수신 시각으로 연속 PENDING 구간을 만든다. 길이 = 첫 PENDING 수신 ~ 다음 비-PENDING 수신.
  누적 = 각 구간 끝에서 직전 5 s 창 안의 PENDING 시간 합(떨림=짧게 반복되는 PENDING 을 잡기 위한 값).
  명령 중 = 구간 안 status 의 cmd 속도 필드(있으면)가 0 이 아닌 구간.
단위: s. 사용: pending_stats.py <출력 json> <bag 폴더 또는 .db3>..."""
import json, os, sys, collections
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

out, bags = sys.argv[1], sys.argv[2:]
ALL, per = [], {}
for bag in bags:
    uri = bag
    try:
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        r.set_filter(rosbag2_py.StorageFilter(topics=['/stall_detector/status_json']))
    except Exception as e:
        per[bag] = {'error': str(e)[:100]}; continue
    seq = []
    while r.has_next():
        _, raw, t = r.read_next()
        try:
            d = json.loads(deserialize_message(raw, String).data)
        except Exception:
            continue
        st = d.get('sim_time')                       # Gate 자신의 시각(있으면). bag 수신 시각은 기록 지연으로 뭉친다
        seq.append((float(st) if isinstance(st, (int, float)) and st > 0 else t * 1e-9, d.get('state') or d.get('state_name'), d))
    if not seq:
        continue
    ep, start, mid = [], None, []
    for t, s, d in seq:
        if s == 'STALL_PENDING':
            if start is None:
                start, mid = t, []
            mid.append(d)
        elif start is not None:
            ep.append({'t0': start, 'dur': t - start, 'next': s}); start = None
    if start is not None:
        ep.append({'t0': start, 'dur': seq[-1][0] - start, 'next': 'BAG_END'})
    for i, e in enumerate(ep):
        end = e['t0'] + e['dur']
        e['sum5s'] = sum(min(x['dur'], max(0.0, x['t0'] + x['dur'] - (end - 5.0))) for x in ep[:i + 1])
    gaps = np.diff([s[0] for s in seq])
    used_sim = isinstance(seq[0][2].get('sim_time'), (int, float))
    states = collections.Counter(s for _, s, _ in seq)
    per[bag.split('local_data/')[-1]] = {'duration_s': round(seq[-1][0] - seq[0][0], 1), 'status_msgs': len(seq), 'status_gap_p50': round(float(np.median(gaps)), 3) if len(gaps) else None,
                                        'states': dict(states), 'time_source': 'gate sim_time' if used_sim else 'bag receive', 'pending_episodes': len(ep), 'max_pending_s': round(max([e['dur'] for e in ep], default=0), 3),
                                        'next_state': dict(collections.Counter(e['next'] for e in ep))}
    ALL += [dict(e, bag=bag.split('local_data/')[-1]) for e in ep]
d = np.array([e['dur'] for e in ALL]); s5 = np.array([e['sum5s'] for e in ALL])
summary = {'bags_with_status': sum(1 for v in per.values() if 'status_msgs' in v), 'total_status_s': round(sum(v.get('duration_s', 0) for v in per.values()), 1), 'episodes': len(ALL)}
if len(ALL):
    summary.update(dur_percentiles={q: round(float(np.percentile(d, q)), 3) for q in (50, 90, 95, 99, 100)},
                   count_over={str(x): int((d > x).sum()) for x in (0.2, 0.3, 0.4, 0.5, 0.75, 1.0, 1.4)},
                   ended={k: int(v) for k, v in collections.Counter(e['next'] for e in ALL).items()},
                   sum5s_percentiles={q: round(float(np.percentile(s5, q)), 3) for q in (50, 95, 99, 100)},
                   count_sum5s_over={str(x): int((s5 > x).sum()) for x in (0.5, 0.75, 1.0, 1.5)},
                   non_normal_end=[{k: e[k] for k in ('bag', 'dur', 'next')} for e in ALL if e['next'] not in ('NORMAL', 'BAG_END')][:40],
                   longest=[{k: (round(e[k], 3) if isinstance(e[k], float) else e[k]) for k in ('bag', 'dur', 'next', 'sum5s')} for e in sorted(ALL, key=lambda e: -e['dur'])[:12]])
json.dump({'summary': summary, 'per_bag': per, 'episodes': ALL}, open(out, 'w'), ensure_ascii=False, indent=1)
print(json.dumps(summary, ensure_ascii=False, indent=1))
for k, v in per.items():
    if v.get('pending_episodes') or 'error' in v:
        print(k, v)
