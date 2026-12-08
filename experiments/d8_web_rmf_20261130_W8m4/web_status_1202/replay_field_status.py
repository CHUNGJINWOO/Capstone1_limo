#!/usr/bin/env python3
"""[Claude-04] 오늘 실차 Central rosbag의 상태 토픽(/d5/edge/state, /d3/central/state, /d5/gate/status)을
Agent snapshot()과 서버 distributed_view()에 그대로 넣어 '웹에 보였을 값'을 1 s 간격으로 만든다.
읽기 전용·ROS 노드 없음·실차 접속 없음. 가정: Agent 보고가 지연 없이 서버에 도착(state_age 0).
사용: replay_field_status.py <후보 candidate 폴더> <bag_0.db3> <out.jsonl>"""
import copy, json, sqlite3, sys, threading, time
from pathlib import Path
cand, bag, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
fc = cand / 'fleet_control'
sys.path[:0] = [str(fc / 'server'), str(fc / 'agent/limo_robot_agent'), str(fc / 'tests'), str(fc / 'rmf_adapter')]
sys.dont_write_bytecode = True
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from limo_robot_agent import distributed_adapter as da
import test_phase5_guide as baseline

cls = next(c for c in vars(da).values() if isinstance(c, type) and 'snapshot' in vars(c))
db = sqlite3.connect('file:%s?mode=ro&immutable=1' % bag, uri=True)
ids = {n: i for i, n in db.execute('select id,name from topics')}
names = {'edge': '/d5/edge/state', 'central': '/d3/central/state', 'gate': '/d5/gate/status'}
series = {k: [(t, json.loads(deserialize_message(d, String).data)) for t, d in
              db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids[v],))]
          for k, v in names.items()}
t0 = max(s[0][0] for s in series.values()); t1 = min(s[-1][0] for s in series.values())

fx = baseline.Guide(); fx.setUp()
try:
    f = fx.f
    f.cfg = copy.copy(f.cfg); f.cfg.distributed_d4 = True; f.cfg.central_goal_gate = True
    agent = object.__new__(cls)                         # __init__(ROS 노드 생성) 없이 snapshot()만 쓴다
    agent.lock = threading.Lock(); agent.active = None
    pos = {k: -1 for k in series}
    with out.open('w') as w:
        t = t0
        while t <= t1:
            agent.samples = {}
            for k, s in series.items():
                while pos[k] + 1 < len(s) and s[pos[k] + 1][0] <= t:
                    pos[k] += 1
                ts, d = s[pos[k]]
                agent.samples[k] = (time.monotonic() - (t - ts) * 1e-9, d)
            state = agent.snapshot()
            r = f.robots['R']
            r.update(state=state, state_ts=time.time())
            r['online'] = True
            for key in ('first_seen', 'last_seen', 'agent', 'map_version', 'map_meta'):
                r.setdefault(key, None)                    # 표시와 무관한 등록 정보(이 재현에서는 없음)
            view = f.robot_view(r)
            raw_edge = series['edge'][pos['edge']][1]
            truth = {'clock_gate': raw_edge.get('clock_gate'), 'adapter_connected': (raw_edge.get('adapter') or {}).get('connected'),
                     'link_connected': raw_edge.get('link_connected'),
                     'central_age_ms': series['central'][pos['central']][1].get('age_ms')}
            w.write(json.dumps({'t_s': round((t - t0) * 1e-9, 1), 'robot': view, 'truth': truth}, default=str) + '\n')
            t += 1_000_000_000
    print('samples', int((t1 - t0) * 1e-9) + 1)
finally:
    fx.tearDown()
