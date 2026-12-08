#!/usr/bin/env python3
"""맵핑 중 ROS 그래프 점검(읽기 전용, Domain 231): 중복 노드 이름, 핵심 토픽 발행자, TF 부모 중복, QoS 비호환.

필요성: 통합 launch 에 SLAM·Frontier 를 Agent 가 따로 띄우므로 중복 노드·TF 이중 발행·QoS 불일치로 조용히 끊긴 연결이
없는지 확인해야 한다. 속도 토픽은 구독하지 않고 그래프 정보만 읽는다(구독하면 맵핑이 차단된다).
사용: s0_graph_check.py <run> <결과 json>  — 시뮬 스택이 기동돼 있어야 하며, 스스로 잠금 맵핑을 시작·종료한다."""
import collections, json, sys, time, uuid
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from s0_api import Fleet

f = Fleet(sys.argv[1]); R = {'checks': []}


def check(n, ok, d=None):
    R['checks'].append({'name': n, 'ok': bool(ok), 'detail': d}); print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else f' :: {str(d)[:500]}'), flush=True)


st, res = f.lease('acquire'); ep = ((res or {}).get('lease') or res).get('epoch'); f.set_mode('MAPPING', ep)
assert f.wait(lambda: (f.mode() or {}).get('operating_mode', {}).get('mode') == 'MAPPING', 40)
time.sleep(2); f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'START', 'epoch': ep, 'idempotency_key': uuid.uuid4().hex[:10]})
ok = f.wait(lambda: (f.mapping() or {}).get('state') == 'MAPPING', 60); check('잠금 맵핑 시작', ok, f.mapping()); f.lease('renew'); time.sleep(8)
rclpy.init(); n = rclpy.create_node('s0_graph_check'); tf = collections.defaultdict(set)
cb = lambda m: [tf[t.child_frame_id].add(t.header.frame_id) for t in m.transforms]
n.create_subscription(TFMessage, '/tf', cb, 100)
n.create_subscription(TFMessage, '/tf_static', cb, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
end = time.time() + 6
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
names = collections.Counter(f'{ns.rstrip("/")}/{x}' for x, ns in n.get_node_names_and_namespaces())
R['nodes'] = dict(names)
dup = {k: v for k, v in names.items() if v > 1}
check('중복 노드 이름 없음', not dup, dup)
pubs = lambda t: sorted(i.node_name for i in n.get_publishers_info_by_topic(t))
R['publishers'] = {t: pubs(t) for t in ('/tf', '/tf_static', '/map', '/scan', '/scan_slam', '/odom', '/odom_nav2', '/cmd_vel', '/cmd_vel_raw', '/cmd_vel_locked', '/limo_driver/cmd_vel', '/fleet/nav_cmd_vel')}
print(json.dumps(R['publishers']))
for t in ('/map', '/scan', '/scan_slam', '/odom', '/odom_nav2', '/cmd_vel_raw', '/fleet/nav_cmd_vel'):
    check(f'{t} 발행자 1', len(R['publishers'][t]) == 1, R['publishers'][t])
check('잠금: /cmd_vel·/limo_driver/cmd_vel 발행자 0', not R['publishers']['/cmd_vel'] and not R['publishers']['/limo_driver/cmd_vel'], R['publishers'])
R['tf'] = {c: sorted(p) for c, p in tf.items()}
check('TF: 자식 프레임마다 부모 1', all(len(p) == 1 for p in tf.values()), R['tf'])
check('TF: map→odom→base_footprint→base_link 연결', tf.get('odom') == {'map'} and tf.get('base_footprint') == {'odom'} and tf.get('base_link') == {'base_footprint'}, R['tf'])
check('slam_toolbox 1개·frontier 1개', sum(v for k, v in names.items() if k.endswith('/slam_toolbox')) == 1 and sum(v for k, v in names.items() if k.endswith(('/fleet_frontier_candidates', '/explore_node', '/explore'))) == 1, [k for k in names if 'slam' in k or 'frontier' in k or 'explore' in k])
bad = []
for topic, _ in n.get_topic_names_and_types():
    if '/_action/' in topic:
        continue
    P, S = n.get_publishers_info_by_topic(topic), n.get_subscriptions_info_by_topic(topic)
    for p in P:
        for s in S:
            if s.node_name == 's0_graph_check':
                continue
            why = []
            if s.qos_profile.reliability == ReliabilityPolicy.RELIABLE and p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT:
                why.append('reliability')
            if s.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL and p.qos_profile.durability == DurabilityPolicy.VOLATILE:
                why.append('durability')
            if why:
                bad.append([topic, p.node_name, s.node_name, why])
R['qos_incompatible'] = bad
check('QoS 비호환 연결 없음', not bad, bad)
st, res = f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'STOP', 'epoch': ep, 'session_id': f.mapping().get('session_id'), 'idempotency_key': uuid.uuid4().hex[:10]})
check('STOP', f.wait(lambda: (f.mapping() or {}).get('state') == 'STOPPED', 60), f.mapping()); f.lease('release')
n.destroy_node(); rclpy.shutdown()
R['fail'] = sum(not c['ok'] for c in R['checks'])
open(sys.argv[2], 'w').write(json.dumps(R, ensure_ascii=False, indent=1))
print(f"{len(R['checks'])} 항목, 실패 {R['fail']}")
