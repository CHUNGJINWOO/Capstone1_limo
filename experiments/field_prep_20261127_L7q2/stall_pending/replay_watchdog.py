#!/usr/bin/env python3
"""실차 bag 의 Gate 상태 순서를 Watchdog 의 on_gate 에 그대로 넣어 변형별 FAILSAFE 횟수를 센다(가짜 시계 = bag 수신 시각).

한계: 11/18~19 의 Gate 상태에는 fault_latched·boot_id·fault_epoch 가 없어 상태 이름에서 만들어 넣는다(세대 고정, 래치·차단은
FAILSAFE/LATCHED 일 때만). 당시에는 Watchdog 이 없었으므로 '그때 있었다면'의 계산이며, 차단 뒤 로봇 동작 변화는 반영하지 않는다.
차단 뒤에는 다음 NORMAL 에서 재무장했다고 가정한다. 사용: replay_watchdog.py <episodes json(pending_stats)> <motion_watchdog.py>..."""
import importlib.util, json, sys, types
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
SRC = Path(__file__).resolve().parents[2] / 'overnight_integration_20261127_N9k3/offline_s0/ws/src/limo_robot_agent/limo_robot_agent'
pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(SRC)]; sys.modules['limo_robot_agent'] = pkg
stats = json.load(open(sys.argv[1])); root = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data')
bags = [b for b, v in stats['per_bag'].items() if 'status_msgs' in v]
seqs = {}
for b in bags:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(root / b), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/stall_detector/status_json'])); s = []
    while r.has_next():
        _, raw, t = r.read_next()
        d = json.loads(deserialize_message(raw, String).data); st = d.get('sim_time') if '--sim-time' in sys.argv else None
        s.append((float(st) if st else t * 1e-9, d.get('state') or d.get('state_name')))
    seqs[b] = s
OUT = {}
for k, path in enumerate(a for a in sys.argv[2:] if a != '--sim-time'):
    spec = importlib.util.spec_from_file_location(f'limo_robot_agent.wd{k}', path); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    T = [0.0]; m.time = types.SimpleNamespace(monotonic=lambda: T[0])
    trips = {}; total_pending_trips = 0
    for b, s in seqs.items():
        w = m.MotionWatchdog.__new__(m.MotionWatchdog)
        w.enforce_gate_health = True; w.gate_generation = None; w.gate_healthy = False; w.state = m.LOCKED; w.gate_t = None; w.idle_proof_t = None
        w.gate_pending_since = None; w._publish_zero = lambda: None
        def to(st, why, w=w, b=b):
            if st == m.FAILSAFE:
                trips.setdefault(b, []).append(cur[0])
            w.state = st
        w.to = to
        for t, state in s:
            T[0] = t; cur = [state]
            bad = state not in ('NORMAL', 'STALL_PENDING')
            w.on_gate(types.SimpleNamespace(data=json.dumps({'state': state, 'fault_latched': bad, 'cmd_blocked': False, 'boot_id': 'g', 'fault_epoch': 0})))
            if state == 'NORMAL' and w.state != m.AUTHORIZED:
                w.state = m.AUTHORIZED
    by = {}
    for v in trips.values():
        for st in v:
            by[st] = by.get(st, 0) + 1
    dur = sum(s[-1][0] - s[0][0] for s in seqs.values())
    OUT[path.split('field_prep_20261127_L7q2/')[-1].split('overnight_integration_20261127_N9k3/')[-1]] = {'trips_by_triggering_state': by, 'pending_trips': by.get('STALL_PENDING', 0),
        'minutes_per_pending_trip': round(dur / 60 / by['STALL_PENDING'], 1) if by.get('STALL_PENDING') else None, 'data_s': round(dur, 1)}
print(json.dumps(OUT, ensure_ascii=False, indent=1))
json.dump(OUT, open(Path(sys.argv[1]).with_name('replay_watchdog_sim_time.json' if '--sim-time' in sys.argv else 'replay_watchdog.json'), 'w'), ensure_ascii=False, indent=1)
