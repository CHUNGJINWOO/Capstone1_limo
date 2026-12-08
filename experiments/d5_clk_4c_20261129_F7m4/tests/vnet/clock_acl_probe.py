"""[시험 도구] 4C 역할별 SROS2 허용·거부(실행 중 Enforce). 발행·구독 **객체를 만들 수 있는가**만 본다(자료는 보내지 않는다).

사용: clock_acl_probe.py <central_net|edge_clock> <결과 파일>   — 환경의 enclave가 신원을 정한다(실행기 책임).
기대와 모두 같으면 종료 0. 보안이 켜져 있지 않으면 시험 불성립(종료 1). 거부는 객체 생성 예외로 나타난다.
한계: 수신부(clock_ingest) enclave는 rclpy 노드가 필요로 하는 권한이 없어 이 도구로 시험하지 않는다(수신부의 허용은 정상 실행,
  central_net 신원으로 수신부를 띄우는 거부는 D5_SEC_BREAK=ingest_as_central 실행, 수신부의 발행 금지는 정적 권한 시험).
"""
import json
import os
import sys

EXPECT = {
    'central_net': [('sub', '/edge/clock_health', False), ('sub', '/edge/clock_probe_resp', False),
                    ('pub', '/central/clock_probe_req', True), ('pub', '/edge/clock_health', False),
                    ('pub', '/edge/clock_probe_resp', False)],
    'edge_clock': [('pub', '/edge/clock_health', True), ('pub', '/edge/clock_probe_resp', True),
                   ('sub', '/central/clock_probe_req', True), ('sub', '/edge/clock_health', False),
                   ('pub', '/edge/cmd_envelope', False)],
}
NODES = {'central_net': 'd5_central_net', 'edge_clock': 'd5_edge_clock'}


def judge(rows, secure):
    return bool(secure and rows and all(r['created'] == r['expected'] for r in rows))


def main(role, out):
    import rclpy
    from std_msgs.msg import String
    secure = os.environ.get('ROS_SECURITY_ENABLE') == 'true' and os.environ.get('ROS_SECURITY_STRATEGY') == 'Enforce'
    rows, error = [], None
    try:
        rclpy.init()
        node = rclpy.create_node(NODES[role])
        for kind, topic, expected in EXPECT[role]:
            row = {'kind': kind, 'topic': topic, 'expected': expected, 'created': False, 'error': None}
            try:
                if kind == 'pub':
                    node.create_publisher(String, topic, 1)
                else:
                    node.create_subscription(String, topic, lambda m: None, 1)
                row['created'] = True
            except Exception as exc:                        # 거부. 원문에는 경로가 섞일 수 있어 종류만 남긴다
                row['error'] = type(exc).__name__
            rows.append(row)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as exc:
        error = type(exc).__name__
    result = {'role': role, 'secure': secure, 'rows': rows, 'error': error,
              'pass': error is None and len(rows) == len(EXPECT[role]) and judge(rows, secure)}
    with open(out + '.tmp', 'w') as f:
        json.dump(result, f)
    os.replace(out + '.tmp', out)
    print(json.dumps(result))
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
