"""[시험 전용 공격자] 상태 보고를 **한 번도 보내지 않고** 프로브에만 답하는 응답자(4C 통합 B13).

조건: 정상 보고기와 같은 SROS2 enclave·같은 HMAC 키를 가진 다른 참가자(= 같은 보안 신원의 다른 프로세스), 자기 session_id,
벽시각 편향 +5 ms(허용 오차 20 ms 안이라 반영되면 추정이 움직인다). 기대: Central이 거부하고 래치하며 추정이 바뀌지 않는다.
출력: 응답마다 t2_mono_ns를 남긴다(Central의 수락 기록과 대조). 키·서명 값은 쓰지 않는다. 주행 명령 경로의 권한은 없다.
사용: clock_rogue.py --hmac-key-file <0600> [--robot-id limo-01] [--bias-ns 5000000] [--clock-qos reliable|best_effort]
"""
import argparse
import json
import sys
import time
from pathlib import Path

CAND = Path(__file__).resolve().parents[2] / 'candidate'
sys.path[:0] = [str(CAND / 'edge_link'), str(CAND / 'clock_sync')]

import rclpy                                                   # noqa: E402
from rclpy.executors import ExternalShutdownException          # noqa: E402
from std_msgs.msg import String                                # noqa: E402

import clock_link                                              # noqa: E402
from edge_clock_reporter import QOS                            # noqa: E402

MAX_BIAS_NS = 10_000_000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--hmac-key-file', required=True)
    ap.add_argument('--robot-id', default='limo-01')
    ap.add_argument('--bias-ns', type=int, default=5_000_000)
    ap.add_argument('--clock-qos', choices=tuple(QOS), default='reliable')
    a, ros_args = ap.parse_known_args()
    if abs(a.bias_ns) > MAX_BIAS_NS:
        sys.exit('ROGUE_BIAS_REFUSED')
    key = clock_link.load_key(a.hmac_key_file)
    boot, session = clock_link.read_boot_id(), clock_link.secrets.token_hex(8)
    rclpy.init(args=ros_args)
    node = rclpy.create_node('d5_edge_clock')
    pub = node.create_publisher(String, '/edge/clock_probe_resp', QOS[a.clock_qos])

    def on_probe(m):
        t2 = time.monotonic_ns()
        reply = clock_link.probe_reply(m.data, a.robot_id, boot, a.bias_ns, key, t2, time.time_ns(), session_id=session)
        if reply is not None:
            pub.publish(String(data=reply))
            print('clock_rogue: REPLY ' + json.dumps({'t2_mono_ns': t2, 'seq': json.loads(reply).get('seq'), 'session': session[:8],
                                                      't_wall': time.time()}), flush=True)
    node.create_subscription(String, '/central/clock_probe_req', on_probe, QOS[a.clock_qos])
    print('clock_rogue: ready session=%s' % session[:8], flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
