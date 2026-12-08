"""LIMO(Edge) 시계 상태 보고기 — P0-3의 Edge 쪽(제안 문서의 `ros_clock_probe_node`는 파일이 없어 새로 작성).

하는 일: (1) 자기 chrony 상태를 HMAC 서명해 /edge/clock_health 로 보낸다(2 Hz). (2) /central/clock_probe_req 에 /edge/clock_probe_resp 로
즉시 답한다. 그 밖의 발행·구독은 없다. 주행 명령 경로와 무관하며, 이 프로세스가 죽거나 멈추면 Central이 만료로 판정해 닫는다.
chrony 질의가 실패하면 상태를 보내지 않는다(낡은 값을 반복하지 않음). 시스템 시계를 바꾸지 않는다.
4C: 프로브 응답에도 상태 보고와 같은 session_id를 서명해 넣는다(Central이 '상태를 보낸 그 실행의 응답'인지 확인한다). 두 발행자는
    한 참가자(context)에 두며, Central은 두 writer의 GID 앞 12 B가 같은지 본다. 그 비교가 확인된 RMW·Fast DDS 판본이 아니면
    시작하지 않는다(clock_runtime_check, 종료 78). Central과 보고기는 함께 바꿔야 한다(옛 보고기의 응답은 래치 = 닫힘).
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
import deploy_guard                                        # noqa: E402  (D6-HOOK-1)
import startup_guard                                       # noqa: E402

import rclpy                                               # noqa: E402
from rclpy.executors import ExternalShutdownException      # noqa: E402
from rclpy._rclpy_pybind11 import RCLError                 # noqa: E402  [V3b]
from rclpy.node import Node                                # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy        # noqa: E402
from std_msgs.msg import String                            # noqa: E402

import clock_link                                          # noqa: E402
import clock_runtime_check                                 # noqa: E402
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
        self.match_counts = {}                             # [계측] 발행자별 맺어진 구독자 수(바뀔 때만 기록)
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
        if TRACE:                                          # [계측] 매칭 시각 해상도 10 ms(발행 타이머와 분리)
            self.create_timer(0.01, self.trace_match, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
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
        """[계측] **발행자 쪽**에서 구독자가 맺어진 시각과 수의 변화. 수신 쪽이 받을 준비가 됐다는 뜻은 아니다."""
        for name, pub in (('health', self.health_pub), ('probe_resp', self.resp_pub)):
            n = pub.get_subscription_count()
            if self.match_counts.get(name, 0) != n:
                self.match_counts[name] = n
                trace('match_count', pub=name, count=n, session=self.session_id[:8])
            if name not in self.traced and n > 0:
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
        data = clock_link.health_message(
            'edge', self.robot_id, self.boot_id, self.session_id, self.seq, item[0], item[1], self.key, self.declared)
        subs = self.health_pub.get_subscription_count() if TRACE else 0
        wall, mono = time.time(), time.monotonic()           # [계측] 발행 호출 직전 시각
        self.health_pub.publish(String(data=data))
        if TRACE:                                            # 기록은 발행 뒤에 해서 발행을 늦추지 않는다
            trace('health_publish', seq=self.seq, session=self.session_id[:8], matched=subs, pub_wall=wall, pub_mono=mono,
                  call_ms=round((time.monotonic() - mono) * 1000, 3), sample_age_ms=round((mono - item[2]) * 1000, 3))

    def on_probe(self, m):
        t2_mono = time.monotonic_ns()
        pair = read_adj()                                  # (벽시각, raw) 한 쌍. 실패하면 raw 없이 답한다(후보 C는 그 표본을 버림)
        t2_wall, t2_raw = pair if pair else (time.time_ns(), None)
        with self.lock:
            bias, raw_bias = self.bias_ns, self.source.raw_bias_ns
        reply = clock_link.probe_reply(m.data, self.robot_id, self.boot_id, bias, self.key, t2_mono, t2_wall, t2_raw, raw_bias,
                                       session_id=self.session_id)
        if reply is not None:
            mono = time.monotonic()
            self.resp_pub.publish(String(data=reply))
            if TRACE:
                # t2_mono_ns는 응답 본문에 실리는 값이라 Central 기록과 대조하면 **어느 보고기의 응답인지** 알 수 있다(본문 변경 없음).
                try:
                    seq = json.loads(m.data).get('seq')
                except (ValueError, AttributeError):
                    seq = None
                trace('probe_reply', probe_seq=seq, t2_mono_ns=t2_mono, session=self.session_id[:8], pub_mono=mono,
                      matched=self.resp_pub.get_subscription_count())



def _shutdown_race(exc):
    """[V3b 2026-11-30] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError만 정상 종료로 본다(컨텍스트가 살아 있으면 결함)."""
    return isinstance(exc, RCLError) and not rclpy.ok()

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
    # D6-HOOK-1: Edge가 Central에 '선언'하는 프로파일(--edge-profile, 기본 real_drive)을 그대로 배포 검사에 쓴다.
    # 선언은 real_drive인데 합성 시계를 켜는 모순(이전에는 시작은 되고 승인만 거부됨)을 시작 단계에서 막는다.
    deploy_guard.enforce('edge_clock', a.edge_profile, {'allow_synthetic_clock': a.allow_synthetic_clock})
    trace('process_main')
    startup_guard.arm('edge_clock')
    key = clock_link.load_key(a.hmac_key_file)
    rclpy.init(args=ros_args)
    node = Reporter(a, key)
    startup_guard.stage('participant')
    why = clock_runtime_check.runtime_problem()            # 참가자가 생긴 뒤(적재된 라이브러리 확인 가능). 통과 전에는 spin하지 않는다
    if why is not None:
        print('edge_clock: CLOCK_RUNTIME_NOT_VERIFIED %s' % why, file=sys.stderr, flush=True)
        node.poller.stop_event.set()
        node.destroy_node()
        rclpy.try_shutdown()
        sys.exit(78)
    startup_guard.ready()
    trace('node_ready', session=node.session_id[:8])
    try:
        rclpy.spin(node)
    except RCLError as exc:                   # [V3b] 컨텍스트가 닫힌 뒤의 대기 집합 오류(k8a-normal)만 정상 종료
        if not _shutdown_race(exc):
            raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.poller.stop_event.set()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
