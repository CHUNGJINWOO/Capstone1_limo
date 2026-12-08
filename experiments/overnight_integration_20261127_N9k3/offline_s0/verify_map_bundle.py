#!/usr/bin/env python3
"""저장된 지도 bundle(PGM·YAML·manifest·posegraph)을 검증한다. 로봇·ROS 운영 환경에 연결하지 않는다.

필요성: "SAVE 성공"은 파일이 생겼다는 뜻일 뿐이다. 특히 map_saver 는 unknown 을 픽셀 205 로 쓰는데, YAML 의 free_thresh 가
(255-205)/255 = 0.196078 보다 크면 map_server 가 unknown 을 free 로 읽어 미탐색 영역을 주행 가능으로 만든다.
알고리즘: PGM 픽셀 → p=(negate? v : 255-v)/255 → p>occupied_thresh 점유(100), p<free_thresh 자유(0), 그 외 unknown(-1).
--map-server 를 주면 실제 nav2_map_server 를 격리 Domain 232 에서 띄워 같은 YAML 을 읽히고 셀 수를 대조한다.
이 검사는 파일 일관성 검사이며 지도가 실제 공간과 맞는지(안전한 지도인지)는 확인하지 못한다."""
import argparse, collections, hashlib, json, os, subprocess, sys, time
from pathlib import Path
import yaml

ap = argparse.ArgumentParser(); ap.add_argument('bundle'); ap.add_argument('--map-server', action='store_true'); ap.add_argument('--out')
a = ap.parse_args(); B = Path(a.bundle); R = {'bundle': B.name, 'checks': []}


def check(name, ok, detail=''):
    R['checks'].append({'name': name, 'ok': bool(ok), 'detail': detail}); print(('PASS ' if ok else 'FAIL ') + name + (f' :: {detail}' if detail else ''))


meta = yaml.safe_load((B / 'map.yaml').read_text()); raw = (B / meta['image']).read_bytes()
tok, i = [], 0
while len(tok) < 4:                                      # P5 헤더: 주석을 건너뛰며 magic, width, height, maxval
    while raw[i:i + 1].isspace():
        i += 1
    if raw[i:i + 1] == b'#':
        i = raw.index(b'\n', i) + 1; continue
    j = i
    while not raw[j:j + 1].isspace():
        j += 1
    tok.append(raw[i:j]); i = j
w, h, mx = int(tok[1]), int(tok[2]), int(tok[3]); px = raw[i + 1:]
check('PGM 형식·크기', tok[0] == b'P5' and mx == 255 and len(px) == w * h, f'{w}x{h}, {len(px)} bytes')
hist = collections.Counter(px); R['pixel_histogram'] = {str(k): v for k, v in sorted(hist.items())}


def cls(v):
    p = (v if meta.get('negate') else 255 - v) / 255.0
    return 'occupied' if p > meta['occupied_thresh'] else 'free' if p < meta['free_thresh'] else 'unknown'


cnt = collections.Counter()
for v, n in hist.items():
    cnt[cls(v)] += n
R['cells'] = dict(cnt)
check('trinary 모드', meta.get('mode', 'trinary') == 'trinary', str(meta.get('mode')))
check('map_saver 표준 픽셀(0/205/254)만 존재', set(hist) <= {0, 205, 254}, str(sorted(hist)))
check('unknown 픽셀 205 가 unknown 으로 읽힘(free_thresh < 0.19608)', cls(205) == 'unknown', f"free_thresh={meta['free_thresh']}")
check('임계값 순서', 0 < meta['free_thresh'] < meta['occupied_thresh'] < 1)
check('unknown·free·occupied 모두 존재', all(cnt[k] > 0 for k in ('free', 'occupied', 'unknown')), str(dict(cnt)))
mf = B / 'manifest.json'
if mf.exists():
    m = json.loads(mf.read_text())
    check('manifest 크기·해상도·원점 일치', (m['width'], m['height'], m['resolution']) == (w, h, meta['resolution']) and [round(x, 6) for x in m['origin']] == [round(float(x), 6) for x in meta['origin']])
    for key, name in (('pgm_sha256', 'map.pgm'), ('yaml_sha256', 'map.yaml'), ('posegraph_sha256', 'map.posegraph'), ('posegraph_data_sha256', 'map.posegraph.data')):
        want = m['sha256'].get(key)
        if want:
            f = B / name
            check(f'sha256 일치: {name}', f.is_file() and hashlib.sha256(f.read_bytes()).hexdigest() == want)
if a.map_server:
    env = dict(os.environ, ROS_DOMAIN_ID='232', ROS_LOCALHOST_ONLY='1')
    srv = subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-r', '__node:=verify_map_server', '-p', f'yaml_filename:={(B / "map.yaml").resolve()}'],
                           env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    code = r'''
import json, sys, rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from lifecycle_msgs.srv import ChangeState
rclpy.init(); n = rclpy.create_node('verify_map_client'); got = []
c = n.create_client(ChangeState, '/verify_map_server/change_state')
assert c.wait_for_service(timeout_sec=15)
for t in (1, 3):
    f = c.call_async(ChangeState.Request()); c.remove_pending_request(f)
    q = ChangeState.Request(); q.transition.id = t; f = c.call_async(q); rclpy.spin_until_future_complete(n, f, timeout_sec=10); assert f.result().success
n.create_subscription(OccupancyGrid, '/map', got.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
for _ in range(100):
    rclpy.spin_once(n, timeout_sec=0.1)
    if got: break
g = got[0]; d = list(g.data)
print(json.dumps({'free': d.count(0), 'occupied': d.count(100), 'unknown': d.count(-1), 'width': g.info.width, 'height': g.info.height}))
'''
    try:
        out = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True, timeout=45)
        if out.returncode:
            check('nav2_map_server 로드', False, out.stderr[-500:])
        else:
            g = json.loads(out.stdout.strip().splitlines()[-1]); R['map_server'] = g
            check('nav2_map_server 로드', (g['width'], g['height']) == (w, h), str(g))
            check('map_server 셀 수 = PGM 계산', all(g[k] == cnt[k] for k in ('free', 'occupied', 'unknown')))
    finally:
        os.killpg(srv.pid, 9); srv.wait()
fails = sum(not c['ok'] for c in R['checks']); R['fail'] = fails
if a.out:
    Path(a.out).write_text(json.dumps(R, ensure_ascii=False, indent=1))
print(f"{len(R['checks'])} 항목, 실패 {fails}; cells={dict(cnt)}")
sys.exit(1 if fails else 0)
