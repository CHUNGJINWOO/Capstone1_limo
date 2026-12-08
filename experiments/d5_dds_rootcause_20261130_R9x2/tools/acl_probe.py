#!/usr/bin/env python3
"""ACL 시험용 탐침(진단 전용). 역할: pub | sub. SROS2 환경변수는 호출자가 준다.
sub: /probe/topic 구독을 만든다. 권한이 없으면 **예외로 실패해야 한다**(충돌도, 조용한 성공도 결함). 만들어지면 T초 동안 받은 개수를 센다.
출력(마지막 줄, JSON): {"role","created":bool,"error":예외 종류 또는 null,"received":개수,"libs":[적재된 DDS 라이브러리 경로]}
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

role, dur = sys.argv[1], float(sys.argv[2])
out = {'role': role, 'created': False, 'error': None, 'received': 0, 'libs': []}
rclpy.init()
node = Node('probe_pub' if role == 'pub' else 'probe_sub', enable_rosout=False, start_parameter_services=False)
# 적재 목록은 노드(=RMW·DDS 적재) 뒤에 읽는다
out['libs'] = sorted({l.split()[-1] for l in open('/proc/self/maps') if 'libfastrtps' in l or 'librmw_fastrtps' in l or 'libfastcdr' in l})
print('node ok ' + ' '.join(out['libs']), flush=True)
try:
    if role == 'pub':
        pub = node.create_publisher(String, '/probe/topic', 10)
        out['created'] = True
        end = time.monotonic() + dur
        while time.monotonic() < end:
            pub.publish(String(data='probe'))
            rclpy.spin_once(node, timeout_sec=0.05)
    else:
        got = []
        print('step sub', flush=True)
        try:
            node.create_subscription(String, '/probe/topic', got.append, 10)
            out['created'] = True
        except Exception as exc:                      # 기대: 권한 거부 시 여기로
            out['error'] = '%s: %s' % (type(exc).__name__, str(exc)[:160])
        end = time.monotonic() + dur
        while out['created'] and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        out['received'] = len(got)
finally:
    print(json.dumps(out), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
