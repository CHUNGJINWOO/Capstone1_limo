"""LIMO(Edge) 시계 상태 보고기 — P0-3의 Edge 쪽(제안 문서의 `ros_clock_probe_node`는 파일이 없어 새로 작성).

하는 일: (1) 자기 chrony 상태를 HMAC 서명해 /edge/clock_health 로 보낸다(2 Hz). (2) /central/clock_probe_req 에 /edge/clock_probe_resp 로
즉시 답한다. 그 밖의 발행·구독은 없다. 주행 명령 경로와 무관하며, 이 프로세스가 죽거나 멈추면 Central이 만료로 판정해 닫는다.
chrony 질의가 실패하면 상태를 보내지 않는다(낡은 값을 반복하지 않음). 시스템 시계를 바꾸지 않는다.
사용: edge_clock_reporter.py --robot-id limo-01 --hmac-key-file <0600> [--chrony-source chronyc|synthetic:<json> --allow-synthetic-clock]
"""
import argparse
import json
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'clock_sync'))
import startup_guard                                       # noqa: E402

import rclpy                                               # noqa: E402
from rclpy.executors import ExternalShutdownException      # noqa: E402
from rclpy.node import Node                                # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy        # noqa: E402
from std_msgs.msg import String                            # noqa: E402

import clock_link                                          # noqa: E402
from filters import read_adj                               # noqa: E402

# 시계 토픽 QoS. 'reliable'은 P0-3 원안. 'best_effort'(후보 D)는 최신 1개만: 늦은 재전송이 대기열에 쌓이지 않고, 잃으면 다음 주기를 쓴다.
QOS = {'reliable': QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
       'best_effort': QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)}


# [계측] D5_CLOCK_TRACE=1일 때만 단계별 시각을 남긴다. 판정·발행 내용은 바꾸지 않는다. 키·서명 값은 기록하지 않는다.
# t_wall은 다른 로그와 맞추는 용도, t_mono는 같은 PC의 패킷·감시 기록과 간격을 재는 용도다(단위 s).
TRACE = os.environ.get('D5_CLOCK_TRACE') == '1'


def trace(stage, **data):
    if TRACE:
        print('edge_clock: TRACE ' + json.dumps({'stage': stage, 't_wall': time.time(), 't_mono': time.monotonic(), **data}), flush=True)


class Reporter(Node):
    def __init__(self, a, key):
        super().__init__('d5_edge_clock')
        self.robot_id, self.key = a.robot_id, key
        self.boot_id = clock_link.read_boot_id()
        self.session_id = clock_link.secrets.token_hex(8)
        self.seq = 0
        self.bias_ns = 0
        self.lock = threading.Lock()
        self.pending = None
        self.traced = set()                                # [계측] 이미 기록한 단계
        qos = QOS[a.clock_qos]
        self.health_pub = self.create_publisher(String, '/edge/clock_health', qos)
        self.resp_pub = self.create_publisher(String, '/edge/clock_probe_resp', qos)
        self.create_subscription(String, '/central/clock_probe_req', self.on_probe, qos)
        source = self.source = clock_link.ChronySource(a.chrony_source, a.allow_synthetic_clock)
        # SP1: 이 로봇이 어떤 안전 프로파일의 Edge인지와 시계 원천이 실제인지. 지정하지 않으면 real_drive(느슨한 Central이 붙지 못함).
        self.declared = {'edge_profile': a.edge_profile, 'edge_chrony': 'synthetic' if source.synthetic else 'chronyc'}
        self.poller = clock_link.ChronyPoller(source, self._sample, self._error)
        self.create_timer(0.05, self.flush, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.errors = 0
        self.poller.start()

    def _sample(self, line, bias_ns):                      # chrony 스레드
        with self.lock:
            self.bias_ns = bias_ns
            self.pending = (line, bias_ns, time.monotonic())

    def _error(self, why):
        self.errors += 1
        if self.errors % 10 == 1:
            print('edge_clock: chrony 질의 실패 %s (누적 %d)' % (why, self.errors), flush=True)

    def trace_match(self):
        """[계측] 상대 구독자가 처음 맺어진 시각(=이 발행자의 표본이 전달될 수 있는 첫 시점). 20 Hz로 보므로 해상도는 50 ms."""
        for name, pub in (('health', self.health_pub), ('probe_resp', self.resp_pub)):
            if name not in self.traced and pub.get_subscription_count() > 0:
                self.traced.add(name)
                trace('matched_' + name, session=self.session_id[:8])

    def flush(self):
        if TRACE:
            self.trace_match()
        with self.lock:
            item, self.pending = self.pending, None
        if item is None or time.monotonic() - item[2] > clock_link.HEALTH_PERIOD_S:
            return                                         # 낡은 표본은 보내지 않는다
        self.seq += 1
        if TRACE and 'health' in self.traced and 'first_matched_publish' not in self.traced:
            self.traced.add('first_matched_publish')
            trace('first_matched_publish', seq=self.seq, session=self.session_id[:8])
        self.health_pub.publish(String(data=clock_link.health_message(
            'edge', self.robot_id, self.boot_id, self.session_id, self.seq, item[0], item[1], self.key, self.declared)))

    def on_probe(self, m):
        t2_mono = time.monotonic_ns()
        pair = read_adj()                                  # (벽시각, raw) 한 쌍. 실패하면 raw 없이 답한다(후보 C는 그 표본을 버림)
        t2_wall, t2_raw = pair if pair else (time.time_ns(), None)
        with self.lock:
            bias, raw_bias = self.bias_ns, self.source.raw_bias_ns
        reply = clock_link.probe_reply(m.data, self.robot_id, self.boot_id, bias, self.key, t2_mono, t2_wall, t2_raw, raw_bias)
        if reply is not None:
            self.resp_pub.publish(String(data=reply))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robot-id', required=True)
    ap.add_argument('--hmac-key-file', required=True)
    ap.add_argument('--chrony-source', default='chronyc')
    ap.add_argument('--allow-synthetic-clock', action='store_true', help='시험 전용')
    ap.add_argument('--clock-qos', choices=('reliable', 'best_effort'), default='reliable')
    ap.add_argument('--edge-profile', choices=('real_drive', 'real_no_drive', 'mock', 'gazebo'), default='real_drive',
                    help='이 LIMO(또는 모의 Edge)의 안전 프로파일 선언. Central의 프로파일과 맞아야 승인된다')
    a, ros_args = ap.parse_known_args()
    trace('process_main')
    startup_guard.arm('edge_clock')
    key = clock_link.load_key(a.hmac_key_file)
    rclpy.init(args=ros_args)
    node = Reporter(a, key)
    startup_guard.stage('participant')
    startup_guard.ready()
    trace('node_ready', session=node.session_id[:8])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.poller.stop_event.set()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
