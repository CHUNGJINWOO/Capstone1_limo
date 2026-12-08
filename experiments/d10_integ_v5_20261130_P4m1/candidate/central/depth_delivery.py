"""별도 DDS 참가자에서 Central의 예상 Depth 점군 전달을 확인한다.

시작 단계는 둘로 나뉜다. 어느 단계에서도 ready=false이며(주행 불가), 각각 시한이 있고 넘으면 사유를 남기고 끝낸다.
  WAIT_EDGE_SESSION  시계 근거가 정상이 되어 Edge 세션이 열리기 전. 세션이 닫혀 있으면 Depth는 만들어지지 않는다.
  WAIT_DEPTH         세션이 열린 뒤 첫 점군까지(기존 8 s 값).
첫 점군 뒤의 전달 끊김(1.25 s)은 바꾸지 않았다.
대기는 "아직 준비되지 않음"에만 준다. 시계 감시가 래치한 장애(운행 중 장애와 같은 판정)가 보이면 시한을 기다리지 않고 끝낸다."""
import json
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError  # noqa: E402
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from central_core import stamp_ns

SESSION_WAIT_S = 30.0     # 노드 시작 → 세션 열림의 절대 상한(제안값. 정상 격리망 최대 관측 8.6 s)
FIRST_DEPTH_S = 8.0       # 세션 열림 → 첫 Depth
STALE_S = 1.25


def evaluate(now, started, opened, received, latched=None):
    """(ready, code, fatal). 시각은 단조 시계[s]. fatal이면 프로세스를 끝내 launch 가드가 그래프를 닫는다."""
    if received is not None:
        return (False, 'DEPTH_DELIVERY_STALE', True) if now - received > STALE_S else (True, None, False)
    if latched:
        return False, 'DEPTH_DELIVERY_CLOCK_LATCHED', True
    if opened is None:
        if now - started > SESSION_WAIT_S:
            return False, 'DEPTH_DELIVERY_SESSION_TIMEOUT', True
        return False, 'WAIT_EDGE_SESSION', False
    if now - opened > FIRST_DEPTH_S:
        return False, 'DEPTH_DELIVERY_STARTUP_TIMEOUT', True
    return False, 'WAIT_DEPTH', False


class Delivery(Node):
    def __init__(self):
        super().__init__('d3_depth_delivery')
        self.started = time.monotonic()
        self.received_at = None
        self.opened_at = None
        self.latched = None
        self.code = None
        self.stamp = 0
        self.reason = None
        self.pub = self.create_publisher(String, '/d3/central/depth_delivery',
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PointCloud2, '/camera/depth/points', self.receive, qos_profile_sensor_data)
        self.create_subscription(String, '/d3/edge/session', self.session,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/d5/edge/state', self.edge, 1)
        self.create_timer(0.2, self.check)

    def edge(self, msg):
        try:
            gate = json.loads(msg.data).get('clock_gate') or {}
        except (ValueError, AttributeError):
            return
        if gate.get('latched') is True and self.latched is None:
            self.latched = str(gate.get('reason'))[:80]

    def session(self, msg):
        # 처음 열린 시각만 쓴다. 닫혔다 다시 열려도 시한을 새로 주지 않는다.
        try:
            connected = json.loads(msg.data).get('connected') is True
        except (ValueError, AttributeError):
            return
        if connected and self.opened_at is None:
            self.opened_at = time.monotonic()

    def receive(self, msg):
        # 실제 DDS의 수신과 단조 stamp를 확인한다. 콜백은 점군을 복사하거나 투영하지 않는다.
        stamp = stamp_ns(msg.header)
        if ((msg.width, msg.height, msg.point_step, msg.row_step, len(msg.data))
                == (640, 400, 16, 10240, 4096000) and msg.header.frame_id and stamp > self.stamp):
            self.stamp = stamp
            self.received_at = time.monotonic()

    def check(self):
        now = time.monotonic()
        ready, code, fatal = evaluate(now, self.started, self.opened_at, self.received_at, self.latched)
        if code != self.code:
            self.code = code
            self.get_logger().info('depth delivery state=%s t=%.1f session_open_t=%s' % (
                code or 'READY', now - self.started, None if self.opened_at is None else round(self.opened_at - self.started, 1)))
        if fatal:
            self.reason = code
        self.pub.publish(String(data=json.dumps({'ready': ready, 'reason': code, 'last_stamp_ns': self.stamp,
                                                'drive_authority': False})))
        if self.reason:
            self.get_logger().error(self.reason)



def _shutdown_race(exc):
    """[V3b 2026-11-30] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError만 정상 종료로 본다(컨텍스트가 살아 있으면 결함)."""
    return isinstance(exc, RCLError) and not rclpy.ok()

def main():
    rclpy.init()
    node = Delivery()
    try:
        # [V3c] 치명 사유(self.reason)는 래치되고 ready=false가 계속 발행된다. 이전에는 루프를 빠져나가 종료값 3으로 끝났다(k9a-ikill).
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                  # [V3] 정상 종료 경로: 종료 단계 예외로 남기지 않는다
    except RCLError as exc:                   # [V3b] 컨텍스트가 닫힌 뒤의 타이머 생성 실패(k8a-fdaudit)만 정상 종료
        if not _shutdown_race(exc):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0                                  # [V3c] 사유는 상태 토픽(ready=false)·로그로 보고했다. 종료값으로 다시 알리지 않는다


if __name__ == '__main__':
    raise SystemExit(main())
