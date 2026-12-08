"""LIMO(Edge) 시계 상태 보고기 — P0-3의 Edge 쪽(제안 문서의 `ros_clock_probe_node`는 파일이 없어 새로 작성).

하는 일: (1) 자기 chrony 상태를 HMAC 서명해 /edge/clock_health 로 보낸다(2 Hz). (2) /central/clock_probe_req 에 /edge/clock_probe_resp 로
즉시 답한다. 그 밖의 발행·구독은 없다. 주행 명령 경로와 무관하며, 이 프로세스가 죽거나 멈추면 Central이 만료로 판정해 닫는다.
chrony 질의가 실패하면 상태를 보내지 않는다(낡은 값을 반복하지 않음). 시스템 시계를 바꾸지 않는다.
사용: edge_clock_reporter.py --robot-id limo-01 --hmac-key-file <0600> [--chrony-source chronyc|synthetic:<json> --allow-synthetic-clock]
"""
import argparse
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

REL = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)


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
        self.health_pub = self.create_publisher(String, '/edge/clock_health', REL)
        self.resp_pub = self.create_publisher(String, '/edge/clock_probe_resp', REL)
        self.create_subscription(String, '/central/clock_probe_req', self.on_probe, REL)
        source = clock_link.ChronySource(a.chrony_source, a.allow_synthetic_clock)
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

    def flush(self):
        with self.lock:
            item, self.pending = self.pending, None
        if item is None or time.monotonic() - item[2] > clock_link.HEALTH_PERIOD_S:
            return                                         # 낡은 표본은 보내지 않는다
        self.seq += 1
        self.health_pub.publish(String(data=clock_link.health_message(
            'edge', self.robot_id, self.boot_id, self.session_id, self.seq, item[0], item[1], self.key)))

    def on_probe(self, m):
        t2_mono, t2_wall = time.monotonic_ns(), time.time_ns()
        with self.lock:
            bias = self.bias_ns
        reply = clock_link.probe_reply(m.data, self.robot_id, self.boot_id, bias, self.key, t2_mono, t2_wall)
        if reply is not None:
            self.resp_pub.publish(String(data=reply))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robot-id', required=True)
    ap.add_argument('--hmac-key-file', required=True)
    ap.add_argument('--chrony-source', default='chronyc')
    ap.add_argument('--allow-synthetic-clock', action='store_true', help='시험 전용')
    a, ros_args = ap.parse_known_args()
    startup_guard.arm('edge_clock')
    key = clock_link.load_key(a.hmac_key_file)
    rclpy.init(args=ros_args)
    node = Reporter(a, key)
    startup_guard.stage('participant')
    startup_guard.ready()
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
