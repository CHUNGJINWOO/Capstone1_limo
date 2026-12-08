#!/usr/bin/env python3
"""웹 맵핑 SLAM 의 스캔 입력 확인(시뮬 전용, 모터 잠금 + /sim/push, Domain 231). START → 로봇을 밀어 이동 → 지도 성장·Karto 광선 수
오류·SLAM 명령줄을 기록. 안전 보류 여부는 판정하지 않는다(SLAM 이 남아 있으면 성장은 관찰된다). 사용: s0_scan_check.py <run> <결과 폴더>"""
import json, os, sys, threading, time, uuid
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray
from rclpy.qos import QoSProfile, DurabilityPolicy
from s0_api import Fleet

RUN = Path(sys.argv[1]).resolve(); OUT = Path(sys.argv[2]).resolve(); OUT.mkdir(parents=True)
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
f = Fleet(RUN); LEASE = {}
rclpy.init(); n = rclpy.create_node('s0_scan_probe'); S = {'cells': [], 'xy': None, 'dist': 0.0, 'drv': 0}


def truth(m):
    x, y = m.data[:2]
    if S['xy']:
        S['dist'] += ((x - S['xy'][0]) ** 2 + (y - S['xy'][1]) ** 2) ** .5
    S['xy'] = (x, y)


n.create_subscription(OccupancyGrid, '/map', lambda m: S['cells'].append(sum(1 for v in m.data if v >= 0)), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Float64MultiArray, '/sim/ground_truth', truth, 50)
n.create_subscription(Twist, '/limo_driver/cmd_vel', lambda m: S.update(drv=S['drv'] + int(abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3)), 50)
pub = n.create_publisher(Twist, '/sim/push', 10)
st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
f.set_mode('MAPPING', LEASE['epoch'])
assert f.wait(lambda: (lambda o: o.get('mode') == 'MAPPING' and (o.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 60)
time.sleep(1)
st, res = f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'START', 'epoch': LEASE['epoch'], 'idempotency_key': uuid.uuid4().hex}); assert st == 202, (st, res)
end = time.time() + 30
while time.time() < end and not S['cells']:
    rclpy.spin_once(n, timeout_sec=.05)
last_renew = time.time()


def run(v, w, t):
    global last_renew
    stop = time.time() + t; sent = 0
    while time.time() < stop:
        if time.time() - sent > .05:
            m = Twist(); m.linear.x = float(v); m.angular.z = float(w); pub.publish(m); sent = time.time()
        if time.time() - last_renew > 5:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2); last_renew = time.time()
        rclpy.spin_once(n, timeout_sec=.02)


run(0, 0, 5); start_cells = S['cells'][-1] if S['cells'] else 0; d0 = S['dist']
for v, w, t in ((0.12, 0, 8), (0, 0.4, 4), (0.12, 0, 8), (0, -0.4, 8), (0.12, 0, 8), (0, 0.4, 8), (0, 0, 8)):
    run(v, w, t)
d = next(iter((RUN / 'agent_state/mapping_worker').glob('*/slam.log')))
worker = (((f.robot() or {}).get('state') or {}).get('mapping_worker') or {})
res = {'cells_start': start_cells, 'cells_end': S['cells'][-1] if S['cells'] else 0, 'map_updates': len(S['cells']), 'dist_m': round(S['dist'] - d0, 2),
       'beam_count_errors': d.read_text(errors='replace').count('LaserRangeScan contains'), 'driver_nonzero_msgs': S['drv'],
       'slam_args': json.loads((d.parent / 'processes.json').read_text())[0]['cmd'][-4:], 'worker': worker.get('status'), 'hold': worker.get('hold')}
(OUT / 'summary.json').write_text(json.dumps(res, ensure_ascii=False, indent=1)); print('scan_check', json.dumps(res, ensure_ascii=False), flush=True)
rclpy.shutdown()
