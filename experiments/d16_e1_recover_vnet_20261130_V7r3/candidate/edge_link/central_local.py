"""D5 Central 로컬 쪽 프로세스 — D3 그래프(Central-local SHM, lo-only netns)에 붙는 DDS 참가자.

무엇: central_net이 검사해 넘긴 Edge 센서를 D3 staging 토픽(/d3/edge/*)에 원본 직렬화 바이트 그대로 발행한다. 반대 방향으로는
      Nav2 속도(/central/cmd_vel)와 목표 게이트의 authorization(/d5/gate/authority)·세션 열기 요청(/d5/operator/edge)만 넘긴다.
      Edge DDS 도메인에는 참가자를 만들지 않는다(SHM과 Tailscale UDP 경로 분리).
단절 정책: IPC가 끊기면 /d3/edge/session connected=false를 한 번 알려 D3 Fence가 그래프를 닫게 하고(복구만으로 재개하지 않음),
      Edge 상태를 link_connected=false로 낸다. 센서 수신 복구는 주행 권한 복구가 아니다.
중복 writer 방어: /central/cmd_vel과 /d5/gate/authority의 발행자가 2개 이상이면 값을 버리고 사유를 상태에 남긴다.
      로컬 ROS 그래프의 이름·개수 검사는 인증이 아니다(R-8 한계).
단위: 속도 [m/s, rad/s], 나이 [s].
"""
import argparse
import json
import queue
import struct
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'clock_sync'))
import deploy_guard                                        # noqa: E402  (D6-HOOK-1)
import d5_wire as wire   # noqa: E402

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rel(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)


class CentralLocal(Node):
    def __init__(self, a):
        super().__init__('d5_central_local')
        self.a = a
        self.inbox: "queue.Queue" = queue.Queue(maxsize=2000)
        self.link = wire.Link(a.ipc, server=True, on_frame=self._on_frame,
                              on_state=lambda ok, why: self.inbox.put(('link', ok, why, 0)))
        self.inbox_drops = 0
        self.last_session = None
        self.link_up = False
        self.writer_fault = {}
        # 시계 근거의 소비 측 독립 감시(P0-3): central_net이 죽거나 멈추면 여기서 만료를 보고 D3 세션과 게이트를 닫는다.
        self.clock_gate = None
        self.net_clock_latched = None
        self.recover_seq = 0                      # [R] central_net이 알린 복구 순번 중 이 프로세스가 반영한 마지막 값
        self.last_edge = None                     # 마지막으로 게시한 Edge 상태(시계 차단 알림에 재사용)
        if a.require_clock_sync:
            import clock_link
            self.clock_gate = clock_link.ClockGate()
        self.age_log = open(a.age_log, 'a', buffering=1) if a.age_log else None
        # D3 central_ingress의 구독 QoS와 맞춘 발행 QoS(D3 qos(key): odom depth 20, tf depth 100, static·session transient local).
        self.pubs = {
            wire.SCAN: self.create_publisher(LaserScan, '/d3/edge/scan', qos_profile_sensor_data),
            wire.ODOM: self.create_publisher(Odometry, '/d3/edge/odom_nav2', rel(20)),
            wire.TF: self.create_publisher(TFMessage, '/d3/edge/tf', rel(100)),
            wire.TF_STATIC: self.create_publisher(TFMessage, '/d3/edge/tf_static', TL),
            wire.LDC: self.create_publisher(CompressedImage, '/d3/edge/depth/ldc', rel(2)),
            wire.CAMINFO: self.create_publisher(CameraInfo, '/d3/edge/depth/camera_info', rel(2)),
            wire.IMU: self.create_publisher(Imu, '/d3/edge/imu', qos_profile_sensor_data),
        }
        if a.sim_clock:
            self.pubs[wire.CLOCK] = self.create_publisher(Clock, '/clock', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.session_pub = self.create_publisher(String, '/d3/edge/session', TL)
        self.edge_pub = self.create_publisher(String, '/d5/edge/state', rel(1))
        self.create_subscription(Twist, '/central/cmd_vel', self.on_twist, 1)
        self.create_subscription(String, '/d5/gate/authority', self.on_authority, 1)
        self.create_subscription(String, '/d5/operator/edge', self.on_operator, 10)
        # 분산 Watchdog: 브리지의 감독 증거를 net으로, LIMO가 요청한 전체 취소를 브리지로 넘긴다.
        self.cancel_req_pub = self.create_publisher(String, '/d5/wd/cancel_request', rel(4))
        self.create_subscription(String, '/d5/wd/supervision', self.on_supervision, 1)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.005, self.tick, clock=steady)
        self.create_timer(0.5, self.heartbeat_state, clock=steady)
        if self.clock_gate is not None:
            self.create_timer(0.05, self.clock_tick, clock=steady)
        self.link.start()

    # ---- 시계 근거 ----
    def clock_verdict(self):
        """(ok, reason): 이 프로세스의 만료 감시와 central_net이 스스로 래치한 실패를 함께 본다."""
        if self.clock_gate is None:
            return True, 'NOT_REQUIRED'
        if self.net_clock_latched:
            return False, self.net_clock_latched
        return self.clock_gate.ok, self.clock_gate.reason

    def clock_tick(self):
        changed = self.clock_gate.check(time.monotonic_ns())
        if changed is None:
            return
        ok, reason = changed
        self.get_logger().warn('clock gate ok=%s reason=%s latched=%s t_wall=%.4f' % (ok, reason, self.clock_gate.latched, time.time()))
        if not ok and self.clock_gate.latched:
            self.close_clock(reason)

    def apply_recover_marker(self, cs):
        """[R] central_net이 운영자 복구로 감시 세대를 바꿨으면 이 프로세스의 소비 측 감시도 같은 새 세대로 바꾼다.

        조건(모두): 복구 순번이 지금까지 본 것보다 크다 · 표식의 새 세션 ID가 형식에 맞다 · 함께 온 감시 상태(hb)가 **그 새 세션 ID**다.
        표식 없이 세션 ID만 바뀐 상태는 이전과 똑같이 SYNC_MONITOR_RESTARTED로 래치된다(이 함수가 아무것도 하지 않으므로).
        여기서 푸는 것은 '시계 근거' 래치뿐이다. 풀린 뒤에도 새 세대의 정상 상태가 와야 판정이 정상이 되고, 주행 권한은 이 프로세스가
        만들지 않는다(게이트의 새 arm·새 목표가 있어야 authorization이 생긴다). central_net이 다시 래치하면 아래에서 다시 닫는다."""
        rec = cs.get('recover')
        if not isinstance(rec, dict):
            return
        seq, sid, hb = rec.get('recover_seq'), rec.get('session'), cs.get('hb') or {}
        if type(seq) is not int or seq <= self.recover_seq or not isinstance(sid, str) or len(sid) != 16:
            return
        if hb.get('central_session_id') != sid:
            return                                         # 새 세대의 상태가 아직 오지 않았다. 올 때까지 래치를 유지한다
        self.recover_seq = seq
        self.clock_gate.reset_for(sid)
        self.net_clock_latched = None
        self.get_logger().warn('clock gate: operator recovery seq=%d session=%s… t_wall=%.4f' % (seq, sid[:8], time.time()))

    def close_clock(self, reason):
        """세션을 닫고(Central D3 Fence가 그래프를 닫는다) 게이트에 즉시 알린다. 재동기화만으로 다시 열지 않는다."""
        if self.last_session is not None and self.last_session.get('connected'):
            self.last_session = {**self.last_session, 'connected': False}
            self.session_pub.publish(String(data=json.dumps(self.last_session)))
        last = self.last_edge or {'link_connected': False}
        self.edge_pub.publish(String(data=json.dumps({**last, 'clock_gate': {'ok': False, 'reason': reason, 'latched': True}})))
        self.link.send(wire.AUTHORITY, json.dumps({'authorize': False}).encode())

    def _on_frame(self, channel, payload, ts):
        try:
            self.inbox.put_nowait(('frame', channel, payload, ts))
        except queue.Full:
            self.inbox_drops += 1                          # 처리 지연 시 새 프레임을 버린다(backlog 누적 금지)

    # ---- net → local ----
    def tick(self):
        for _ in range(500):
            try:
                kind, a, b, ts = self.inbox.get_nowait()
            except queue.Empty:
                return
            if kind == 'link':
                self.on_link(a, b)
                continue
            channel, payload = a, b
            age = (time.monotonic_ns() - ts) * 1e-9
            if channel == wire.SESSION:
                self.last_session = json.loads(payload)
                if self.last_session.get('connected') and not self.clock_verdict()[0]:
                    self.last_session = {**self.last_session, 'connected': False}
                self.session_pub.publish(String(data=json.dumps(self.last_session)))
            elif channel == wire.NET_STATUS:
                d = json.loads(payload)
                d.update(link_connected=True, ipc_age_s=round(age, 4), writer_fault=self.writer_fault,
                         inbox_drops=self.inbox_drops, wire_dropped=dict(self.link.dropped))
                if self.clock_gate is not None:
                    cs = (d.get('adapter') or {}).get('clock_sync') or {}
                    self.apply_recover_marker(cs)
                    if cs.get('net_latched') and self.net_clock_latched is None:
                        self.net_clock_latched = str(cs['net_latched'])[:80]
                        self.get_logger().warn('clock gate: central_net latched %s t_wall=%.4f' % (self.net_clock_latched, time.time()))
                        self.close_clock(self.net_clock_latched)
                    # 상태의 발행 시각(단조, 같은 호스트)을 수신 시각으로 쓴다: 큐에서 늙은 상태가 새로워지지 않는다
                    hb = cs.get('hb')
                    self.clock_gate.feed(hb, ts if hb else time.monotonic_ns())
                    self.clock_tick()
                    ok, reason = self.clock_verdict()
                    d['clock_gate'] = {'ok': ok, 'reason': reason,    # latched: 재시작 전까지 풀리지 않는 장애(준비 대기와 구분)
                                       'latched': bool(self.clock_gate.latched or self.net_clock_latched)}
                    self.last_edge = d
                self.edge_pub.publish(String(data=json.dumps(d)))
            elif channel == wire.CANCEL_REQ:
                if age <= 0.5:
                    self.cancel_req_pub.publish(String(data=payload.decode(errors='replace')))
            elif channel in (wire.SCAN, wire.LDC, wire.CAMINFO, wire.IMU) and age > 0.5:
                self.link.dropped[wire.NAMES[channel] + '_stale_local'] += 1
            elif channel in self.pubs:
                self.pubs[channel].publish(payload)
                if self.age_log and channel in (wire.SCAN, wire.ODOM, wire.LDC):
                    # CDR 직렬화: 4바이트 encapsulation 뒤 첫 필드가 header.stamp(int32 sec, uint32 nanosec).
                    # 나이 = 지금 벽시각 - 촬영 stamp. 두 시계가 같을 때(같은 호스트 시험, 또는 측정된 오프셋)만 의미가 있다.
                    sec, nsec = struct.unpack_from('<iI' if payload[1] & 1 else '>iI', payload, 4)
                    # 4번째 열: 직렬화 크기[byte] — 대역 사용량을 pcap과 별개로 흐름별로 보기 위함
                    self.age_log.write('%s,%.6f,%.3f,%d\n' % (wire.NAMES[channel], time.time(),
                                                            (time.time_ns() - sec * 10**9 - nsec) / 1e6, len(payload)))

    def on_link(self, ok, why):
        self.get_logger().warn(f'net IPC {"connected" if ok else "disconnected"}: {why}')
        self.link_up = ok
        if not ok and self.last_session is not None:
            self.last_session = {**self.last_session, 'connected': False}
            self.session_pub.publish(String(data=json.dumps(self.last_session)))
        if not ok:
            self.edge_pub.publish(String(data=json.dumps({'link_connected': False, 'link_reason': why})))

    def heartbeat_state(self):
        if not self.link_up:
            self.edge_pub.publish(String(data=json.dumps({'link_connected': False, 'link_reason': 'IPC_NOT_CONNECTED'})))

    # ---- local → net ----
    def _single_writer(self, topic):
        n = self.count_publishers(topic)
        if n > 1:
            self.writer_fault[topic] = n
            return False
        self.writer_fault.pop(topic, None)
        return True

    def on_twist(self, m):
        if not self._single_writer('/central/cmd_vel'):
            d = {'vx': 0.0, 'wz': 0.0}
        else:
            d = {'vx': m.linear.x, 'wz': m.angular.z}
            if any((m.linear.y, m.linear.z, m.angular.x, m.angular.y)):
                d = {'vx': 0.0, 'wz': 0.0}                 # 차동 구동에 없는 축이 섞이면 정지
        self.link.send(wire.TWIST, json.dumps(d).encode())

    def on_authority(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not self._single_writer('/d5/gate/authority') or not self.clock_verdict()[0]:
            d = {'authorize': False}
        self.link.send(wire.AUTHORITY, json.dumps(d).encode())

    def on_supervision(self, m):
        if self._single_writer('/d5/wd/supervision'):         # 발행자가 둘이면 전달하지 않는다(= LIMO에서 하트비트 상실)
            self.link.send(wire.SUPERVISION, m.data.encode())

    def on_operator(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if d.get('op') in ('open', 'close', 'withdraw'):
            self.link.send(wire.OPERATOR, json.dumps({'op': d['op'], 'request': str(d.get('request') or '')[:32]}).encode())
        elif d.get('op') == 'clock_recover':
            # [R] 시계 래치 복구 요청. 게이트가 붙인 확인서(attest)와 운영자가 본 사유를 그대로 넘긴다. 받아들일지는 central_net이 정한다.
            attest = d.get('attest') if isinstance(d.get('attest'), dict) else None
            msg = json.dumps({'op': 'clock_recover', 'request': str(d.get('request') or '')[:32],
                              'reason': str(d.get('reason') or '')[:80], 'attest': attest}).encode()
            if len(msg) <= wire.MAX_BYTES[wire.OPERATOR]:
                self.link.send(wire.OPERATOR, msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ipc', required=True, help='만들 AF_UNIX 소켓 경로(상위 폴더 0700)')
    ap.add_argument('--sim-clock', action='store_true')
    ap.add_argument('--require-clock-sync', action='store_true', help='P0-3 시계 근거를 이 프로세스에서도 독립 감시')
    ap.add_argument('--age-log', default='', help='채널별 촬영→Central 나이[ms] 기록(같은 시계일 때만 의미)')
    deploy_guard.add_argument(ap)
    a, ros_args = ap.parse_known_args()
    # D6-HOOK-1: launch 밖에서 직접 실행해도 같은 검사를 받는다. --sim-clock은 gazebo·development에서만.
    deploy_guard.enforce('central_local', a.deploy_profile, {'sim_clock': a.sim_clock})
    rclpy.init(args=ros_args)
    node = CentralLocal(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
