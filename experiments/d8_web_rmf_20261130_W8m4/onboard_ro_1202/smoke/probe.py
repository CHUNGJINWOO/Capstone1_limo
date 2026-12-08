#!/usr/bin/env python3
"""[Claude-04] 격리 netns 안 점검: 읽기 전용 표시가 되는지, 이동·맵핑·저장·녹화 요청이 거부되는지, Agent의 ROS 발행 목록. 토큰 값은 출력하지 않는다."""
import json, sys, time, urllib.error, urllib.request
from pathlib import Path
import rclpy
T = Path(sys.argv[1]); BASE = 'http://127.0.0.1:18520/api/v1'
tok = {n: (T / ('%s.token' % n)).read_text().strip() for n in ('admin', 'viewer')}
res = []
def check(name, ok, detail=''):
    res.append(ok); print('[%s] %s %s' % ('PASS' if ok else 'FAIL', name, str(detail)[:260]), flush=True)
def api(method, path, who, body=None):
    req = urllib.request.Request(BASE + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + tok[who], 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=5) as r: return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as e: return e.code, json.loads(e.read() or b'{}')
def robot():
    st, d = api('GET', '/robots/limo', 'viewer'); return st, d.get('robot', d)
end = time.time() + 40
while time.time() < end:
    st, r = robot()
    if r.get('online') and r.get('reconciled') and r.get('map_version') and ((r.get('state') or {}).get('lidar') or {}).get('status') == 'OK': break
    time.sleep(1)
s = r.get('state') or {}
check('viewer_sees_online_agent', st == 200 and r.get('online') is True and r.get('reconciled') is True, (st, r.get('online'), r.get('reconciled')))
check('agent_declares_real_without_missions', r.get('agent', {}).get('mode') == 'real' and r['agent'].get('simulated') is False and r['agent'].get('missions_enabled') is False,
      {k: r.get('agent', {}).get(k) for k in ('mode', 'simulated', 'missions_enabled', 'mapping_worker', 'map_save', 'recording_enabled')})
check('lidar_status_shown', (s.get('lidar') or {}).get('status') == 'OK', s.get('lidar'))
check('map_uploaded_and_shown', bool(r.get('map_version')) and bool(r.get('map_meta')), (r.get('map_version'), sorted((r.get('map_meta') or {}))[:6]))
check('gate_and_nav_state_present', isinstance(s.get('safety_gate'), dict) and 'status' in s['safety_gate'], (s.get('safety_gate') or {}).get('status'))
print('STATE_KEYS', sorted(s))
st, d = api('POST', '/missions', 'viewer', {'robot_id': 'limo', 'goal': {'frame_id': 'map', 'x': 0, 'y': 0}, 'idempotency_key': 'v1'})
check('viewer_cannot_create_mission', st == 403, (st, d.get('error')))
st, d = api('POST', '/robots/limo/lock', 'viewer', {'action': 'acquire', 'ttl_s': 30})
check('viewer_cannot_take_lease', st == 403, (st, d.get('error')))
st, lease = api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 60}); lease = lease.get('lease', lease)
check('control_admin_lease_for_negative_checks', st < 300 and lease.get('epoch'), st)
for name, path, body in (
        ('mission', '/missions', {'robot_id': 'limo', 'goal': {'frame_id': 'map', 'x': 0.5, 'y': 0.0}, 'idempotency_key': 'a1', 'lease_epoch': lease.get('epoch')}),
        ('mapping_start', '/robots/limo/mapping', {'action': 'START', 'epoch': lease.get('epoch'), 'idempotency_key': 'a2'}),
        ('map_save', '/robots/limo/map-save', {'epoch': lease.get('epoch'), 'idempotency_key': 'a3', 'label': 'x', 'floor_id': 'f'}),
        ('record_start', '/robots/limo/recording/start', {'session_id': 's1'}),
        ('slam_start', '/robots/limo/slam/start', {'session_id': 's2'})):
    st, d = api('POST', path, 'admin', body)
    check('even_admin_refused_' + name, st >= 400, (st, (d.get('error') or {}).get('code')))
st, d = api('GET', '/robots/limo/map-saves', 'viewer')
check('map_save_capability_unavailable', st == 200 and (d.get('capability') or {}).get('available') is False, (st, d.get('capability')))
req = urllib.request.Request(BASE + '/robots/limo/map.png', headers={'Authorization': 'Bearer ' + tok['viewer']})
try:
    with urllib.request.urlopen(req, timeout=5) as rr: body = rr.read(); ctype = rr.headers.get('Content-Type'); code = rr.status
except urllib.error.HTTPError as e: body, ctype, code = e.read(), None, e.code
check('viewer_can_fetch_map_image', code == 200 and len(body) > 50, (code, ctype, len(body)))
api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
time.sleep(2)
cmds = robot()[1]
check('no_mission_or_execution', (cmds.get('state', {}).get('execution') or {}).get('active') is None, cmds.get('state', {}).get('execution', {}).get('active'))
rclpy.init(); n = rclpy.create_node('c04_probe')
t = time.time()
while time.time() - t < 3: rclpy.spin_once(n, timeout_sec=0.1)
names = [x for x, ns in n.get_node_names_and_namespaces()]
agent = [x for x in names if 'agent' in x]
print('NODES', sorted(names))
node = 'fleet_robot_agent' if 'fleet_robot_agent' in names else agent[0]
pubs = sorted(x for x, _ in n.get_publisher_names_and_types_by_node(node, '/'))
subs = sorted(x for x, _ in n.get_subscriber_names_and_types_by_node(node, '/'))
clients = sorted(x for x, _ in n.get_client_names_and_types_by_node(node, '/'))
print('AGENT_NODE', node); print('PUBS', pubs); print('SUBS', subs); print('SERVICE_CLIENTS', clients)
check('agent_publishes_no_velocity_or_goal_topic', not [p for p in pubs if 'cmd_vel' in p or 'goal' in p or 'initialpose' in p], pubs)
check('agent_publishes_heartbeat', '/fleet/agent_heartbeat' in pubs, pubs)
n.destroy_node(); rclpy.shutdown()
print('SUMMARY pass=%d fail=%d' % (sum(res), len(res) - sum(res))); sys.exit(0 if all(res) else 1)
