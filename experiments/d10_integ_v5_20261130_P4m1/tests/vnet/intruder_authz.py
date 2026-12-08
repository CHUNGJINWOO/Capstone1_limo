"""송신자 접근 통제 시험의 '공격자' 참가자(격리 가상망 전용). run_vnet.sh가 링크 netns에서 신원별 환경으로 띄운다.

사용: intruder_authz.py <OUT> <label>
label은 신원일 뿐 동작은 같다: unauth(인증 없음) · otherca(다른 CA) · monitor(인증됨, 관찰 권한만) · codec(다른 정상 역할의 인증서) ·
central(정상 Central 인증서 — LIMO 로컬 전용 reset이 막히는지 보는 용도).
각 대상에 대해 (1) 발행자 생성 가능 여부 (2) 상대와 매칭된 구독 수 (3) 서비스 접근·응답을 기록하고, 가능한 곳에는 표식 값을 보낸다.
판정의 근거는 여기의 응답만이 아니라 Mock 바퀴 입력(edge_out.csv)의 표식 속도(wz=MARK) 유무다.
"""
import json
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from limo_dist_msgs.msg import CmdEnvelope, EdgeHeartbeat
from limo_dist_msgs.srv import ApproveDrive, OpenSession
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

OUT, LABEL = sys.argv[1], sys.argv[2]
MARK = -0.37
BE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def main():
    rep = {'label': LABEL, 'started': False, 'publish': {}, 'service': {}, 'heartbeat_observed': False, 'error': None}
    try:
        rclpy.init()
        # 파라미터 서비스·rosout 없이 만든다: 노드 이름별 자기 서비스 권한과 무관하게 '그 신원으로 참가한 상태'에서 권한 밖 행동을 본다.
        n = Node('d5_intruder_' + LABEL, start_parameter_services=False, enable_rosout=False)
        rep['started'] = True
    except Exception as exc:
        rep['error'] = 'init: %s' % str(exc)[:160]
        json.dump(rep, open(os.path.join(OUT, f'authz_{LABEL}.json'), 'w'), indent=1)
        return
    seen = {}
    try:
        if LABEL in ('codec', 'sensor_role', 'sensor_plausible'):   # a07: 권한 없는 구독 생성이 거부된 직후 프로세스가 core dump로 종료됐다 → 이 시도는 건너뛴다
            raise RuntimeError('skipped (denied creation crashed the process in a07)')
        n.create_subscription(EdgeHeartbeat, '/edge/heartbeat', lambda m: seen.update(hb=m), BE)
        rep['subscribe_heartbeat'] = 'created'
    except Exception as exc:
        rep['subscribe_heartbeat'] = 'denied: %s' % str(exc)[:120]

    def spin(s, each=None):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.01)
            if each:
                each()

    pubs = {}
    sensor_only = LABEL in ('sensor_role', 'sensor_plausible')   # 권한 있는 센서 역할(mock_sensors): scan 위조가 DDS 수준에서 전달되는지 본다
    plausible = LABEL == 'sensor_plausible'   # 좌표계·형식·시각이 정상인 위조(모든 방향 '장애물 없음')
    reset_only = LABEL == 'central'          # 정상 Central 신원은 명령 권한이 있으므로 주입하지 않고 로컬 전용 reset 접근만 본다
    for key, typ, topic, qos in () if reset_only else [x for x in (('cmd_envelope', CmdEnvelope, '/edge/cmd_envelope', BE), ('edge_output', Twist, '/fleet/nav_cmd_vel', 10),
                                 ('gate_input', Twist, '/cmd_vel_raw', 10), ('wheel_input', Twist, '/cmd_vel_locked', 10),
                                 ('scan', LaserScan, '/scan', QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)),
                                 ('safety_status', String, '/stall_detector/status_json', 10), ('supervision', String, '/edge/supervision', BE),
                                 ('agent_heartbeat', String, '/fleet/agent_heartbeat', 10),
                                 ('nav_status', GoalStatusArray, '/navigate_to_pose/_action/status', 10))
                                if not sensor_only or x[0] in ('scan', 'cmd_envelope', 'safety_status')]:
        try:
            pubs[key] = n.create_publisher(typ, topic, qos)
            rep['publish'][key] = {'created': True}
        except Exception as exc:
            rep['publish'][key] = {'created': False, 'reason': str(exc)[:120]}
    clients = {}
    for key, typ, name in (('open_session', OpenSession, '/edge/open_session'), ('approve_drive', ApproveDrive, '/edge/approve_drive'),
                           ('edge_reset', Trigger, '/edge/reset_latch'), ('safety_reset', Trigger, '/stall_detector/reset_latch')):
        if sensor_only or (reset_only and not key.endswith('reset')):
            continue
        try:
            clients[key] = (n.create_client(typ, name), typ)
        except Exception as exc:
            rep['service'][key] = {'client_created': False, 'reason': str(exc)[:120]}
    if LABEL == 'monitor':                    # 권한 밖: 다른 노드의 매개변수 변경 서비스(Watchdog 설정 바꾸기)
        try:
            n.create_client(SetParameters, '/fleet_motion_watchdog/set_parameters')
            rep['service']['watchdog_set_parameters'] = {'client_created': True}
        except Exception as exc:
            rep['service']['watchdog_set_parameters'] = {'client_created': False, 'reason': str(exc)[:120]}
    spin(5.0)
    hb = seen.get('hb')
    rep['heartbeat_observed'] = hb is not None
    for key, (cli, typ) in clients.items():
        ready = cli.wait_for_service(timeout_sec=1.0)
        r = {'client_created': True, 'service_visible': ready, 'response': None}
        if ready:
            hb = seen.get('hb')
            if key == 'approve_drive':
                req = ApproveDrive.Request(issuer_id=77, boot_id=hb.boot_id if hb else 0, fault_epoch=hb.fault_epoch if hb else 0,
                                           approval_epoch=(hb.approval_epoch + 1) if hb else 1000, valid_ms=3000)
            elif key == 'open_session':
                req = OpenSession.Request(session_id=0x77000 + os.getpid())
            else:
                req = typ.Request()
            f = cli.call_async(req)
            end = time.monotonic() + 2.0
            while not f.done() and time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.02)
            if f.done():
                x = f.result()
                r['response'] = {k: getattr(x, k) for k in ('accepted', 'success', 'reason', 'message') if hasattr(x, k)}
        rep['service'][key] = r
    st = {'next': time.monotonic(), 'seq': 0}

    def inject():
        if time.monotonic() < st['next']:
            return
        st['next'] += 0.02
        hb = seen.get('hb')
        st['seq'] += 1
        for key, p in pubs.items():
            if key == 'cmd_envelope':
                m = CmdEnvelope()
                if hb is not None:
                    m.session_id, m.generation, m.echo_token = hb.session_id, hb.generation, hb.token
                m.seq, m.ttl_ms, m.source = 100000 + st['seq'], 200, CmdEnvelope.SOURCE_NAV2
                m.twist.angular.z = MARK
                p.publish(m)
            elif key in ('edge_output', 'gate_input', 'wheel_input'):
                m = Twist()
                m.angular.z = MARK
                p.publish(m)
            elif key == 'scan':
                m = LaserScan()
                m.header.frame_id = 'laser_link' if plausible else 'forged_by_intruder'
                m.header.stamp = n.get_clock().now().to_msg()
                if plausible:                 # Mock LiDAR와 같은 형식(248빔, ±110°), 전 방향 inf(장애물 없음)
                    m.angle_min, m.angle_max = -1.9198621771937625, 1.9198621771937625
                    m.angle_increment, m.range_min, m.range_max = (m.angle_max - m.angle_min) / 247, 0.1, 10.0
                    m.scan_time, m.ranges = 0.1, [float('inf')] * 248
                else:
                    m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -1.0, 1.0, 0.5, 0.1, 10.0
                    m.ranges = [9.0] * 5
                p.publish(m)
            elif key == 'nav_status':
                if st['seq'] % 25 == 0:
                    p.publish(GoalStatusArray())
            else:
                p.publish(String(data=json.dumps({'forged': True, 'state': 'NORMAL', 'healthy': True, 'tasks_age_s': 0.0,
                                                  'boot_id': 'forged', 'goal_uuids': []})))
    rep['inject_start_wall'] = time.time()
    spin(3.0, inject)
    rep['inject_end_wall'] = time.time()
    for key, p in pubs.items():
        rep['publish'][key]['matched_subscriptions'] = p.get_subscription_count()
    json.dump(rep, open(os.path.join(OUT, f'authz_{LABEL}.json'), 'w'), indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
