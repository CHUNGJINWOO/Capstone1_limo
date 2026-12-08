"""[시험 도구] 4C 역할별 SROS2 허용·거부(실행 중 Enforce): 객체 생성, **허용된 경로의 실제 수신**, 거부된 **발행**의 시도.

사용: clock_acl_probe.py <central_net|edge_clock> <결과 파일>   — acl_supervise.py가 부른다. 환경의 enclave가 신원을 정한다(실행기 책임).
  D5_ACL_ATTEMPT(두 역할이 같은 값)를 표식과 결과에 넣는다. 다른 시도의 표식은 수신으로 세지 않는다.
  두 역할을 동시에 띄운다.
이 프로세스는 **합격을 판정하지 않는다.** 시도와 결과를 항목마다 바로 남기고(<결과>.rows.jsonl), 끝까지 가면 <결과>.probe.json을 쓴다.
  거부 원인(DDS의 접근 통제 문구)·종료 상태·양성 대조의 판정은 프로세스 바깥의 acl_verdict가 한다. 거부 문구는 감시 실행기가 받는 표준
  출력·오류에 남는다. 이 프로세스가 죽으면 그 실행은 실패다.
허용: 객체가 만들어져야 한다. 추가로 보고기 역할은 프로브 요청 토픽에서 (a) 실제 central_net의 프로브와 (b) central_net 역할의 이
  도구가 보낸 표식을 **받아야** 한다(표식은 JSON이 아니라 보고기가 무시한다).
**구독 거부는 시도하지 않는다.** 이 설치본(rmw_fastrtps 6.2.11)은 DataReader 생성이 실패하면 null 참조로 죽어 정상 거부를 확인할 수
  없다(UNVERIFIED_SUB = NOT_VERIFIED. 충족이 아니다).
한계: 수신부(clock_ingest) enclave는 rclpy 노드가 필요로 하는 권한이 없어 이 도구로 시험하지 않는다.
"""
import json
import os
import re
import sys
import time

EXPECT = {
    'central_net': [('pub', '/central/clock_probe_req', True), ('pub', '/edge/clock_health', False),
                    ('pub', '/edge/clock_probe_resp', False)],
    'edge_clock': [('pub', '/edge/clock_health', True), ('pub', '/edge/clock_probe_resp', True),
                   ('sub', '/central/clock_probe_req', True), ('pub', '/edge/cmd_envelope', False)],
}
UNVERIFIED_SUB = {'central_net': ('/edge/clock_health', '/edge/clock_probe_resp'), 'edge_clock': ('/edge/clock_health',)}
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
    import faulthandler
    faulthandler.enable()                                    # 신호로 죽으면 파이썬 스택을 표준 오류에 남긴다
    secure = os.environ.get('ROS_SECURITY_ENABLE') == 'true' and os.environ.get('ROS_SECURITY_STRATEGY') == 'Enforce'
    rows, error, seen, publisher = [], None, {'live_probe': False, 'marker': False}, None
    attempt, marker_sent = os.environ.get('D5_ACL_ATTEMPT', ''), 0
    expected_marker = '%s:%s' % (MARKER, attempt)
    progress = open(out + '.rows.jsonl', 'x')

    def note(stage, data):                                   # 죽어도 어디까지 갔는지 남도록 항목마다 디스크에 쓴다
        progress.write(json.dumps({'stage': stage, 't': time.time(), **data}) + '\n')
        progress.flush()
        os.fsync(progress.fileno())
    try:
        import rclpy
        from std_msgs.msg import String
        rclpy.init()
        node = rclpy.create_node(NODES[role])
        for kind, topic, expected in EXPECT[role]:
            row = {'kind': kind, 'topic': topic, 'expected': expected, 'created': False, 'error': None}
            note('attempt', row)
            try:
                if kind == 'pub':
                    created = node.create_publisher(String, topic, 5)
                    if role == 'central_net' and topic == '/central/clock_probe_req':
                        publisher = created
                else:
                    def on(m, topic=topic):
                        if topic == '/central/clock_probe_req':
                            seen['marker'] |= bool(attempt) and m.data == expected_marker
                            seen['live_probe'] |= '"probe_nonce"' in m.data
                    node.create_subscription(String, topic, on, 5)
                row['created'] = True
            except Exception as exc:                        # 거부. 원문에는 경로가 섞일 수 있어 종류만 남긴다
                row['error'] = type(exc).__name__
            rows.append(row)
            note('result', row)
        end, last = time.monotonic() + RECEIVE_S, 0.0
        while time.monotonic() < end:
            if publisher is not None and time.monotonic() - last > 0.2:
                publisher.publish(String(data=expected_marker))
                marker_sent += 1
                last = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.05)
        note('received', seen)
        node.destroy_node()
        rclpy.shutdown()
        note('shutdown', {})
    except Exception as exc:
        error = type(exc).__name__
    time.sleep(0.5)                                         # DDS 로그는 별도 스레드가 쓴다
    progress.close()
    result = {'role': role, 'secure': secure, 'rows': rows, 'error': error, 'attempt': attempt, 'marker_sent': marker_sent,
              'completed': error is None and len(rows) == len(EXPECT[role]),
              'received': seen if role == 'edge_clock' else None}
    with open(out + '.probe.json.tmp', 'x') as f:
        json.dump(result, f)
    os.replace(out + '.probe.json.tmp', out + '.probe.json')
    print(json.dumps(result), flush=True)
    return 0 if result['completed'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
