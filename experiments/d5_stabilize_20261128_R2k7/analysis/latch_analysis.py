"""Gazebo 실행 기록에서 Safety Gate 상태 전이와 그 순간의 근거를 뽑는다(읽기 전용).
출력: 상태가 바뀔 때마다 sim 시각, 상태, 명령·바퀴·LiDAR 속도, 전방 최소 거리, ICP inlier, GT 자세, 직전 게이트 목표.
무엇을 보려는가: 래치의 '최초 원인'과 그 뒤 상태(정지·명령·reset 가능 여부)를 시간 순서로 분리한다."""
import csv
import json
import sys
from pathlib import Path

run = Path(sys.argv[1])
gt = [[float(x) for x in l.split(',')] for l in open(run / 'gt.csv') if l.strip()]
topics = []
for line in open(run / 'driver_topics.jsonl'):
    try:
        topics.append(json.loads(line))
    except ValueError:
        pass
results = [(d['t'], d['data']) for d in topics if d['topic'] == 'result']


def gt_at(t):
    best = min(gt, key=lambda r: abs(r[0] - t))
    return [round(v, 3) for v in best[1:4]]


prev = None
for line in open(run / 'gate_status.csv'):
    t, js = line.rstrip('\n').split('\t', 1)
    t, d = float(t), json.loads(js)
    st = d.get('state')
    if st != prev:
        last_goal = [(round(t - rt, 1), r['request_id'][:18], r['outcome'], r['code'][:40]) for rt, r in results if rt <= t][-1:]
        print(json.dumps({'t': round(t % 10000, 1), 'sim': d.get('sim_time'), 'state': st, 'cmd_in': [d.get('cmd_vx_in')],
                          'wheel': d.get('wheel_vx'), 'lidar_v': d.get('lidar_speed'), 'front_min': d.get('min_front_scan_m'),
                          'inliers': d.get('icp_inliers'), 'blocked': d.get('cmd_blocked'), 'latched_flag': d.get('fault_latched'),
                          'safety_state': d.get('safety_state'), 'reset_ready': (d.get('reset') or {}).get('ready') if isinstance(d.get('reset'), dict) else None,
                          'gt_xyyaw': gt_at(t), 'since_last_result': last_goal}, ensure_ascii=False))
        prev = st
