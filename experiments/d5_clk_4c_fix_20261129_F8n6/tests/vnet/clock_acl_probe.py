"""[시험 도구] 4C 역할별 SROS2 허용·거부(실행 중 Enforce): 객체 생성, **허용된 경로의 실제 수신**, 거부 원인의 구분.

사용: clock_acl_probe.py <central_net|edge_clock> <결과 파일>   — 환경의 enclave가 신원을 정한다(실행기 책임). 두 역할을 동시에 띄운다.
허용: 객체가 만들어져야 한다. 추가로 보고기 역할은 프로브 요청 토픽에서 (a) 실제 central_net의 프로브와 (b) central_net 역할의 이
  도구가 보낸 표식을 **받아야** 한다(표식은 JSON이 아니라 보고기가 무시한다).
거부: 객체 생성 예외 **그리고** 이 프로세스의 출력에 그 토픽의 접근 통제 거부 문구(설치본 Fast DDS 2.6.12)가 있어야 '권한 거부'로 센다.
  문구가 없으면 원인 불명(다른 실패일 수 있음)으로 통과하지 않는다. 같은 노드에서 허용 객체가 만들어지는 것이 정상 대조다.
기대와 모두 같으면 종료 0. 보안이 켜져 있지 않으면 시험 불성립(종료 1).
한계: 수신부(clock_ingest) enclave는 rclpy 노드가 필요로 하는 권한이 없어 이 도구로 시험하지 않는다(수신부의 허용은 정상 실행,
  central_net 신원으로 수신부를 띄우는 거부는 D5_SEC_BREAK=ingest_as_central 실행, 수신부의 발행 금지는 정적 권한 시험).
"""
import json
import os
import re
import sys
import tempfile
import time

EXPECT = {
    'central_net': [('sub', '/edge/clock_health', False), ('sub', '/edge/clock_probe_resp', False),
                    ('pub', '/central/clock_probe_req', True), ('pub', '/edge/clock_health', False),
                    ('pub', '/edge/clock_probe_resp', False)],
    'edge_clock': [('pub', '/edge/clock_health', True), ('pub', '/edge/clock_probe_resp', True),
                   ('sub', '/central/clock_probe_req', True), ('sub', '/edge/clock_health', False),
                   ('pub', '/edge/cmd_envelope', False)],
}
NODES = {'central_net': 'd5_central_net', 'edge_clock': 'd5_edge_clock'}


MARKER = 'D5_ACL_MARKER'
RECEIVE_S = 8.0
DENIAL = ('%s topic not found in allow rule', '%s topic denied by deny rule', 'Not found topic access rule for topic %s')


def permission_denied(output, topic):
    """출력에 이 토픽(DDS 이름 rt/…)의 접근 통제 거부 문구가 있는가."""
    mangled = 'rt' + topic
    return any(re.search(re.escape(pattern % mangled) + r'(?![A-Za-z0-9_/])', output) for pattern in DENIAL)


def judge(rows, secure, received=None):
    """허용 행은 생성, 거부 행은 생성 실패 + 권한 거부 원인. received: 역할이 요구하는 수신 확인(dict, 모두 참)."""
    ok = bool(secure and rows and all((r['created'] is True) if r['expected'] else (r['created'] is False and r.get('cause') == 'permission')
                                      for r in rows))
    return ok and all(received.values()) if received is not None else ok


def main(role, out):
    import rclpy
    from std_msgs.msg import String
    secure = os.environ.get('ROS_SECURITY_ENABLE') == 'true' and os.environ.get('ROS_SECURITY_STRATEGY') == 'Enforce'
    rows, error, seen, publisher = [], None, {'live_probe': False, 'marker': False}, None
    capture = tempfile.TemporaryFile(mode='w+b')              # DDS 계층의 출력까지 담으려면 기술자 수준에서 돌린다
    saved = os.dup(1), os.dup(2)
    os.dup2(capture.fileno(), 1)
    os.dup2(capture.fileno(), 2)
    try:
        rclpy.init()
        node = rclpy.create_node(NODES[role])
        for kind, topic, expected in EXPECT[role]:
            row = {'kind': kind, 'topic': topic, 'expected': expected, 'created': False, 'error': None}
            try:
                if kind == 'pub':
                    created = node.create_publisher(String, topic, 5)
                    if role == 'central_net' and topic == '/central/clock_probe_req':
                        publisher = created
                else:
                    def on(m, topic=topic):
                        if topic == '/central/clock_probe_req':
                            seen['marker'] |= m.data.startswith(MARKER)
                            seen['live_probe'] |= '"probe_nonce"' in m.data
                    node.create_subscription(String, topic, on, 5)
                row['created'] = True
            except Exception as exc:                        # 거부. 원문에는 경로가 섞일 수 있어 종류만 남긴다
                row['error'] = type(exc).__name__
            rows.append(row)
        end, last = time.monotonic() + RECEIVE_S, 0.0
        while time.monotonic() < end:
            if publisher is not None and time.monotonic() - last > 0.2:
                publisher.publish(String(data=MARKER))
                last = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as exc:
        error = type(exc).__name__
    time.sleep(0.5)                                         # DDS 로그는 별도 스레드가 쓴다
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(saved[0], 1)
    os.dup2(saved[1], 2)
    capture.seek(0)
    output = capture.read().decode(errors='replace')
    for row in rows:
        if not row['expected'] and not row['created']:
            row['cause'] = 'permission' if permission_denied(output, row['topic']) else 'unknown'
    with open(out + '.log', 'w') as f:                       # 근거 보존. 키 저장소 경로는 가린다
        f.write(re.sub(r'/tmp/d5sec-[A-Za-z0-9]+', '/tmp/d5sec-***', output))
    received = seen if role == 'edge_clock' else None
    result = {'role': role, 'secure': secure, 'rows': rows, 'error': error, 'received': received,
              'pass': error is None and len(rows) == len(EXPECT[role]) and judge(rows, secure, received)}
    with open(out + '.tmp', 'w') as f:
        json.dump(result, f)
    os.replace(out + '.tmp', out)
    print(json.dumps(result))
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
