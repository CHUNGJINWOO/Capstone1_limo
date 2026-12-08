"""호환성 탐침: 한 토픽(큰 표본 포함)의 발행/수신. 보안·전송 설정은 환경변수와 XML이 정하며 이 코드는 관여하지 않는다.
사용: probe.py pub|sub <초> <결과파일>   /probe/topic, Reliable KeepLast 5, 문자열 10 Hz. 크기 PROBE_BYTES(기본 50000 B: 1200 B 분할 경로를 지난다)."""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

role, dur, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
SIZE = int(os.environ.get('PROBE_BYTES', '50000'))     # 1200 B 분할 경로(큰 표본)와 단일 패킷(작은 표본)을 나눠 본다
res = {'role': role, 'bytes': SIZE, 'created': False, 'sent': 0, 'received': 0, 'intact': 0, 'error': None}
try:
    rclpy.init()
    n = Node('probe_' + role)
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT) if os.environ.get('PROBE_BE') == '1' else 5   # 센서 QoS 비교용
    if role == 'pub':
        p = n.create_publisher(String, '/probe/topic', qos)
        def tick():
            p.publish(String(data='%d:' % res['sent'] + 'x' * SIZE))
            res['sent'] += 1
        n.create_timer(0.1, tick)
    else:
        def on(m):
            res['received'] += 1
            res['intact'] += m.data.endswith('x' * SIZE)
        n.create_subscription(String, '/probe/topic', on, qos)
    res['created'] = True
    end = time.time() + dur
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
except Exception as exc:                      # 보안 거부는 생성 예외로 나타난다. 내용(경로 포함)은 앞부분만 남긴다
    res['error'] = '%s: %s' % (type(exc).__name__, str(exc)[:200])
json.dump(res, open(out, 'w'))
print(res)
