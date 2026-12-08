"""[D6 2026-11-30 Claude-03] 구동 토픽 끝점 검사(양성 대조 포함, 관측만 — 구동 토픽에 발행·구독을 만들지 않는다).

왜 새로 만들었나: 'ros2 topic info --no-daemon'은 토픽마다 새 프로세스로 약 0.5 s만 발견을 기다린다. 격리 시험 c2·c6에서는 실제로 떠 있던
Gate의 발행자(/d6/nodrive/gate_sink)조차 찾지 못했는데 빈 출력이 '끝점 0' PASS로 집계됐다 — 발견이 안 된 것을 없음으로 센 잘못이다.

원리
  1) 자식 프로세스(별도 DDS 참가자)가 대조 토픽 /d6/endpoint_check/control_<pid>를 발행한다.
  2) 부모 노드 하나가 같은 시간 동안 발견을 기다린 뒤, 먼저 **대조 토픽의 발행자가 보이는지** 확인한다. 안 보이면 발견이 동작하지 않은 것이므로
     구동 토픽이 비어 있어도 UNCERTAIN(종료값 2)이다.
  3) --expect-publisher 로 준 토픽(예: launch 뒤의 /d6/nodrive/gate_sink)도 보여야 한다. 안 보이면 UNCERTAIN.
  4) 구동 토픽마다 발행자·구독자 수를 센다. 하나라도 있으면 ENDPOINTS_FOUND(종료값 1), 모두 0이면 NO_DRIVE_ENDPOINTS(종료값 0).
한계: 지금의 환경변수(도메인·XML·localhost)로 보이는 그래프만 본다. 다른 도메인, discovery server만 쓰는 참가자, SROS2 참가자는 보이지 않는다
     → 프로세스 이름 검사·물리 모터 격리와 함께 써야 하며, 이 결과만으로 무구동 안전을 증명하지 않는다.
사용: python3 -s drive_endpoint_check.py [--wait 6] [--expect-publisher 토픽]... [--topics 쉼표목록] [--out 결과.json]
"""
import argparse
import json
import os
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import Empty

DRIVE_TOPICS = ('/cmd_vel', '/cmd_vel_raw', '/fleet/nav_cmd_vel', '/limo_driver/cmd_vel')


def control_child(topic, seconds):
    """[학습 주석] 대조용 발행자. 구동과 무관한 Empty 토픽만 만든다. 부모가 먼저 끝나도 시간이 지나면 스스로 종료한다."""
    rclpy.init()
    n = rclpy.create_node('d6_endpoint_control')
    p = n.create_publisher(Empty, topic, 1)
    end = time.time() + seconds
    while time.time() < end and os.getppid() != 1:
        p.publish(Empty())
        time.sleep(0.2)
    n.destroy_node()
    rclpy.try_shutdown()


def verdict(control_pubs, expected, counts):
    """순수 판정 함수(ROS 없음). control_pubs: 대조 토픽 발행자 수, expected: {토픽: 발행자 수}, counts: {토픽: (발행자, 구독자)}."""
    if any(p or s for p, s in counts.values()):
        return 'ENDPOINTS_FOUND', 1                         # 실제로 보인 끝점은 대조가 실패해도 위험 신호로 우선한다
    if control_pubs < 1:
        return 'UNCERTAIN_CONTROL_NOT_DISCOVERED', 2
    missing = sorted(t for t, n in expected.items() if n < 1)
    if missing:
        return 'UNCERTAIN_EXPECTED_NOT_DISCOVERED', 2
    return 'NO_DRIVE_ENDPOINTS', 0


def main():
    if len(sys.argv) == 4 and sys.argv[1] == '--control-child':
        return control_child(sys.argv[2], float(sys.argv[3]))
    ap = argparse.ArgumentParser()
    ap.add_argument('--wait', type=float, default=6.0)
    ap.add_argument('--expect-publisher', action='append', default=[])
    ap.add_argument('--topics', default=','.join(DRIVE_TOPICS))
    ap.add_argument('--out')
    a = ap.parse_args()
    topics = [t for t in a.topics.split(',') if t]
    ctl = '/d6/endpoint_check/control_%d' % os.getpid()
    child = subprocess.Popen([sys.executable, '-s', '-B', os.path.abspath(__file__), '--control-child', ctl, str(a.wait + 5)],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        rclpy.init()
        n = rclpy.create_node('d6_endpoint_check')
        end = time.time() + a.wait                          # 일찍 끝내지 않는다: 늦게 발견되는 구동 끝점을 놓치지 않기 위해 끝까지 기다린다
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        info = lambda t: (n.get_publishers_info_by_topic(t), n.get_subscriptions_info_by_topic(t))
        control = len(info(ctl)[0])
        expected = {t: len(info(t)[0]) for t in a.expect_publisher}
        detail, counts = {}, {}
        for t in topics:
            p, s = info(t)
            counts[t] = (len(p), len(s))
            detail[t] = {'publishers': [e.node_name for e in p], 'subscriptions': [e.node_name for e in s]}
        n.destroy_node()
        rclpy.try_shutdown()
    finally:
        child.terminate()
        try:
            child.wait(5)
        except subprocess.TimeoutExpired:
            child.kill()
    v, rc = verdict(control, expected, counts)
    res = {'verdict': v, 'control_publishers': control, 'expected': expected, 'topics': detail, 'wait_s': a.wait,
           'env': {k: os.environ.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER')}}
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(res, f, indent=1)
    print('control=%d expected=%s counts=%s' % (control, expected, counts))
    for t, d in detail.items():
        if d['publishers'] or d['subscriptions']:
            print('FOUND %s pub=%s sub=%s' % (t, d['publishers'], d['subscriptions']))
    print('RESULT', v)
    return rc


if __name__ == '__main__':
    sys.exit(main())
