# [V3e 2026-11-30 Claude-03] Claude-04 R4m8 edge_observer/edge_auth_observer.py(916d14fc) 재사용. 바꾼 것: --no-watchdog(monitor_only 역할에는
# Watchdog 상태 구독 권한이 없다 — 권한 없는 구독은 rmw 충돌을 일으키므로 만들지 않는다. Watchdog 상태는 wd_observer의 wd.jsonl을 합친다).
# 구독만 한다(구동 승인 권위가 아니다). 보안 정책 변경 없음.
"""[시험 도구 후보] Edge 승인 상태 관측기: LIMO(Edge) 쪽에서 **구독만** 해 승인·세대·Watchdog 상태를 남긴다. Central과 무관하게 산다.

사용: edge_auth_observer.py <새 출력 파일(edge_auth.jsonl)>
기록(한 줄 JSON, 받은 즉시 flush): t[벽시각 s], mono[단조 s], kind
  hb      /edge/heartbeat(20 Hz): approved, approval_epoch, fault_epoch, boot_id, generation, session_id, state, cause
  status  /edge/status_json(5 Hz + 판정 때): 원문 필드 approved, state, reason, boot_id, generation, fault_epoch
  wd      /fleet/motion_watchdog/status: state
  alive   0.1 s마다(기록 없음과 승인 없음을 구분)
권한(SROS2 역할 제안 /d5/observer_auth): 위 세 토픽과 /parameter_events 구독, /parameter_events 발행. **하나라도 빠지면 이 미들웨어는
구독 생성에서 충돌한다** → 실행에 넣기 전에 정책 시험이 필요하다. 이 도구는 아직 어떤 실행기에도 연결하지 않았다.
시각은 수신 시각이다. 늦게 받은 approved=true가 해제 직후의 출력을 승인으로 보이게 할 수 있다(Central 상태 기록도 같은 성질).
Edge 게이트의 자기 보고이므로 Central과는 독립이지만 Edge 게이트와는 독립이 아니다.
"""
import json
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

HB_FIELDS = ('approved', 'approval_epoch', 'fault_epoch', 'boot_id', 'generation', 'session_id', 'state', 'cause')
STATUS_FIELDS = ('approved', 'state', 'reason', 'boot_id', 'generation', 'fault_epoch')


def record(kind, **fields):
    return json.dumps({'t': time.time(), 'mono': time.monotonic(), 'kind': kind, **fields})


def hb_fields(m):
    return {k: getattr(m, k) for k in HB_FIELDS}


def json_fields(data, keys):
    try:
        d = json.loads(data)
    except ValueError:
        return {'unreadable': True}
    return {k: d.get(k) for k in keys} if isinstance(d, dict) else {'unreadable': True}


def main(path, watchdog=True):
    from limo_dist_msgs.msg import EdgeHeartbeat
    out = open(path, 'x')

    def write(line):
        out.write(line + '\n')
        out.flush()
    rclpy.init()
    node = rclpy.create_node('d5_edge_auth_observer', start_parameter_services=False, enable_rosout=False)
    best = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(EdgeHeartbeat, '/edge/heartbeat', lambda m: write(record('hb', **hb_fields(m))), best)
    node.create_subscription(String, '/edge/status_json', lambda m: write(record('status', **json_fields(m.data, STATUS_FIELDS))), 20)
    if watchdog:
        node.create_subscription(String, '/fleet/motion_watchdog/status',
                                 lambda m: write(record('wd', **json_fields(m.data, ('state',)))), 20)
    node.create_timer(0.1, lambda: write(record('alive')), clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
    write(record('start'))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        write(record('stop'))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv[1], watchdog='--no-watchdog' not in sys.argv[2:])
