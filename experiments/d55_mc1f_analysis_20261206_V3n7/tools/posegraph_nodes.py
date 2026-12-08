#!/usr/bin/env python3
"""[d55 후속] 격리 ROS 환경에서 slam_toolbox 가 저장된 pose graph 를 읽게 하고, 최적화된 노드 위치(map 프레임)를 json 으로 뽑는다.
학습 메모: DeserializePoseGraph 서비스 → /slam_toolbox/graph_visualization(MarkerArray) 의 노드 마커 좌표. 노드 시각은 마커에 없다(미확인).
사용: (격리 네임스페이스 안에서) python3 posegraph_nodes.py <확장자 뺀 파일 경로> <새 json>
"""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from slam_toolbox.srv import DeserializePoseGraph
from visualization_msgs.msg import MarkerArray

rclpy.init(); n = Node('pg_reader'); store = {}
qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
def cb(m): store['m'] = m
n.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', cb, qos)
cl = n.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
assert cl.wait_for_service(timeout_sec=30), 'service 없음'
rq = DeserializePoseGraph.Request(); rq.filename = sys.argv[1]; rq.match_type = 1
f = cl.call_async(rq); t0 = time.time()
while not f.done() and time.time()-t0 < 120: rclpy.spin_once(n, timeout_sec=0.2)
print('service done', f.done())
t0 = time.time()
while time.time()-t0 < 25: rclpy.spin_once(n, timeout_sec=0.2)
res = {'markers': []}
if 'm' in store:
    for mk in store['m'].markers:
        res['markers'].append({'ns': mk.ns, 'id': mk.id, 'type': mk.type, 'n_points': len(mk.points), 'pts': [[round(p.x, 3), round(p.y, 3)] for p in mk.points[:5000]] if mk.type in (7, 8, 4, 5) else [[round(mk.pose.position.x, 3), round(mk.pose.position.y, 3)]]})
open(sys.argv[2], 'x').write(json.dumps(res)); print({(m['ns'], m['type']): m['n_points'] for m in res['markers']} if len(res['markers']) < 50 else len(res['markers']))
