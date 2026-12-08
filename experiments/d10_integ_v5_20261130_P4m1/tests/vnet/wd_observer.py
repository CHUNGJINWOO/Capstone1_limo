"""Edge 쪽 관측 전용(발행 없음): Watchdog·Safety Gate·중계 상태와 속도 토픽의 발행자를 $OUT/wd.jsonl에 남긴다.
보안 구성에서는 자기 enclave(/d5/observer_wd)의 구독 권한만 가진다. 시각은 벽시각[s]."""
import json
import sys
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

OUT = sys.argv[1]



def _shutdown_race(exc):
    """[V3 2026-11-29] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError(대기 집합·publish)만 정상 종료로 본다.
    컨텍스트가 아직 살아 있을 때의 오류는 진짜 결함이므로 그대로 올린다."""
    return isinstance(exc, RCLError) and not rclpy.ok()

def main():
    rclpy.init()
    n = Node('d5_wd_observer')
    f = open(OUT + '/wd.jsonl', 'a', buffering=1)

    def rec(kind, **d):
        f.write(json.dumps({'t': time.time(), 'kind': kind, **d}) + '\n')

    def js(kind, keys):
        def on(m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            rec(kind, **{k: d.get(k) for k in keys})
        return on
    n.create_subscription(String, '/fleet/motion_watchdog/status',
                          js('wd', ('state', 'reason', 'last_fault', 'heartbeat_age_s', 'agent_boot_id', 'nav_active', 'forwarded',
                                    # 계측: Watchdog가 이미 발행하는 유휴 증명 입력(구독 권한·발행 내용 변화 없음)
                                    'boot_id', 'ready_to_submit', 'trips', 'rearms', 'nav_status_publishers', 'nav_status_gid',
                                    'nav_status_received', 'status_resubscriptions', 'agent_goal_uuids', 'foreign_goal_uuids',
                                    'idle_proof_age_s', 'last_cancel_return_code', 'cancel_requests', 'cancel_empty',
                                    'cancel_nonempty', 'cancel_rc_nonzero', 'cancel_timeouts', 'gate_status_age_s',
                                    'control_loop_age_s')), 10)
    n.create_subscription(String, '/stall_detector/status_json', js('gate', ('state', 'cmd_blocked', 'fault_latched', 'fault_reasons')), 10)
    n.create_subscription(String, '/edge/supervision_status', js('relay', ('accepted', 'stale_token', 'replayed', 'no_agent', 'bad', 'cancel_timeout', 'late_boot', 'reply_unbound')), 10)
    n.create_subscription(Twist, '/cmd_vel_raw', lambda m: (abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4) and rec('raw', v=m.linear.x, w=m.angular.z), 50)

    # Discovery Server 클라이언트는 자기가 endpoint를 가진 토픽의 상대만 발견한다(w02: 다른 토픽의 writer가 빈 목록).
    # 그래서 writer를 확인하려는 토픽은 모두 구독한다(받은 값은 쓰지 않는다).
    # 시간선: 각 단계의 비영 명령과 하트비트 수신 시각을 남긴다(장애 주입 뒤 '어느 단계가 언제 끊겼는지').
    for key, t in (('nav', '/fleet/nav_cmd_vel'), ('locked', '/cmd_vel_locked')):
        n.create_subscription(Twist, t, lambda m, k=key: (abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4)
                              and rec(k, v=m.linear.x, w=m.angular.z), 50)
    n.create_subscription(String, '/fleet/agent_heartbeat', lambda m: rec('hb'), 10)

    def graph():
        rec('graph', writers={t: sorted(i.node_name for i in n.get_publishers_info_by_topic(t))
                              for t in ('/fleet/nav_cmd_vel', '/cmd_vel_raw', '/cmd_vel_locked', '/fleet/agent_heartbeat')})
    n.create_timer(1.0, graph)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError as exc:
        if not _shutdown_race(exc):
            raise


if __name__ == '__main__':
    main()
