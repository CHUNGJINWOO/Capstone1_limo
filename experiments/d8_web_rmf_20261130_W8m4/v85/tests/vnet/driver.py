"""D5 가상망 시험 드라이버(Local ns, D3 SHM 참가자). 웹/Fleet이 쓰는 것과 같은 /d5 토픽만으로 요청하고,
이동 여부는 Mock Edge가 실제로 받은 명령(edge_out.csv)으로 판정한다. 같은 호스트 시계라 장애 시각과 비교할 수 있다.
시나리오: func(기능·검증·취소·외부목표·keepalive·disarm) / linkcut / netkill / edgerestart / sensorstop / explore / depthcheck
결과: $OUT/result.json (PASS/FAIL 목록과 측정값). 데이터가 없으면 PASS가 아니라 FAIL이다."""
import json
import math
import os
import sys
import time
import uuid

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

OUT, SCEN = sys.argv[1], sys.argv[2]
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class D(Node):
    def __init__(self):
        super().__init__('d5_test_driver')
        self.gate = None
        self.central = None
        self.edge = None
        self.depth = None
        self.results = {}
        self.events = []
        self.history = open(os.path.join(OUT, 'driver_topics.jsonl'), 'a', buffering=1)
        self.create_subscription(String, '/d5/gate/status', lambda m: self.keep('gate', m), TL)
        self.create_subscription(String, '/d3/central/state', lambda m: self.keep('central', m), TL)
        self.create_subscription(String, '/d3/central/depth_delivery', lambda m: self.keep('depth', m), TL)
        self.create_subscription(String, '/d5/edge/state', lambda m: self.keep('edge', m), 1)
        self.create_subscription(String, '/d5/goal/result', self.on_result, 50)
        self.create_subscription(String, '/d5/gate/events', self.on_event, 50)
        self.op = self.create_publisher(String, '/d5/operator/request', 20)
        self.req = self.create_publisher(String, '/d5/goal/request', 20)
        self.cancel_pub = self.create_publisher(String, '/d5/goal/cancel', 20)
        self.ka = self.create_publisher(String, '/d5/goal/keepalive', 20)
        self.checks = []
        self.cmd_n = 0
        self.saved_depth = []
        self.map = None
        self.map_times = []                              # [V3] /map 수신 시각(장애 뒤에도 SLAM 지도가 계속 나오는지)
        self.create_subscription(OccupancyGrid, '/map', lambda m: (setattr(self, 'map', m), self.map_times.append(time.time())), TL)

    def keep(self, name, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        setattr(self, name, d)
        if name in ('central', 'gate'):                 # [V3] 장애 전후 판정용 이력(상태 자체로 판정한다, 프로세스 종료가 아니라)
            self.__dict__.setdefault(name + '_hist', []).append((time.time(), d))
        if name == 'depth':
            self.saved_depth.append(d)
        self.history.write(json.dumps({'t': time.time(), 'topic': name, 'data': d}, ensure_ascii=False) + '\n')

    def on_result(self, m):
        d = json.loads(m.data)
        self.results.setdefault(d['request_id'], []).append((d['outcome'], d['code']))
        self.history.write(json.dumps({'t': time.time(), 'topic': 'result', 'data': d}) + '\n')

    def on_event(self, m):
        d = json.loads(m.data)
        self.events.append(d)
        self.history.write(json.dumps({'t': time.time(), 'topic': 'event', 'data': d}, ensure_ascii=False) + '\n')

    # ---- 도구 ----
    def spin(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def until(self, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if pred():
                return True
        return False

    def check(self, name, ok, detail=''):
        self.checks.append({'name': name, 'status': 'PASS' if ok else 'FAIL', 'detail': str(detail)[:600]})
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {str(detail)[:300]}", flush=True)
        return ok

    def ctl(self, cmd):
        with open(os.path.join(OUT, 'ctl', f'{self.cmd_n}.cmd.tmp'), 'w') as f:
            f.write(cmd)
        os.rename(os.path.join(OUT, 'ctl', f'{self.cmd_n}.cmd.tmp'), os.path.join(OUT, 'ctl', f'{self.cmd_n}.cmd'))
        self.cmd_n += 1

    def event_time(self, cmd):
        for line in open(os.path.join(OUT, 'events.txt')):
            t, c = line.strip().split(' ', 1)
            if c == cmd:
                last = float(t)
        return last

    def nonzero(self, since=0.0, until=1e12):
        rows = []
        try:
            for line in open(os.path.join(OUT, 'edge_out.csv')):
                t, v, w = map(float, line.strip().split(','))
                if since <= t <= until and (abs(v) > 1e-4 or abs(w) > 1e-4):
                    rows.append((t, v, w))
        except (OSError, ValueError):
            pass
        return rows

    def pose(self):
        last = None
        for line in open(os.path.join(OUT, 'edge_pose.csv')):
            p = line.strip().split(',')
            if p[1] == 'POSE':
                last = (float(p[2]), float(p[3]), float(p[4]))
        return last

    def operator(self, **d):
        self.op.publish(String(data=json.dumps(d)))

    def arm(self, expect=True, timeout=8.0):
        self.operator(op='arm', operator='test-admin', central_session=self.gate['central_session'])
        ok = self.until(lambda: self.gate['armed'], timeout)
        if expect:
            self.check('arm', ok, {k: self.gate.get(k) for k in ('armed', 'block_reasons', 'last_reject')})
        return ok

    def goal(self, x, y, rid=None, source='operator', yaw=0.0, **over):
        rid = rid or uuid.uuid4().hex[:12]
        g = self.gate
        d = {'request_id': rid, 'source': source, 'pose': {'frame_id': 'map', 'x': x, 'y': y, 'yaw': yaw},
             'map_id': g['map']['map_id'], 'map_version': g['map']['map_version'], 'central_session': g['central_session'],
             'edge': {k: g['edge'][k] for k in ('boot_id', 'session_id', 'epoch')}, 'ttl_s': 10.0}
        d.update(over)
        self.req.publish(String(data=json.dumps(d)))
        return rid

    def outcome(self, rid, kinds=('SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'INVALIDATED'), timeout=40.0):
        self.until(lambda: any(o in kinds for o, _ in self.results.get(rid, [])), timeout)
        return next(((o, c) for o, c in self.results.get(rid, []) if o in kinds), ('NONE', str(self.results.get(rid))))

    def ready(self, timeout=90.0):
        def ok():
            g = self.gate
            return bool(g) and g.get('map') and g['localization'].get('ok') and not [
                b for b in g['block_reasons'] if not b.startswith('NOT_ARMED')]
        got = self.until(ok, timeout)
        self.spin(6.0)                       # costmap·planner·bt_navigator 활성화 여유
        got = got and ok()
        self.check('graph_ready_only_not_armed', got, (self.gate or {}).get('block_reasons'))
        self.dump_map('map_ready')
        return got

    def dump_map(self, name):
        m = self.map
        if m is None:
            return
        np.savez_compressed(os.path.join(OUT, name + '.npz'), data=np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width),
                            res=m.info.resolution, origin=[m.info.origin.position.x, m.info.origin.position.y])

    def other_end(self):
        """관측된 통로의 두 끝(map 좌표) 중 로봇에서 먼 쪽. 이미 도착한 지점을 다시 목표로 주지 않는다."""
        x, y, _ = self.pose()
        mx, my = x - 1.0, y - 1.0                    # Mock 시작 자세 (1,1,0) = map 원점
        return max(((0.25, 0.0), (0.8, 0.05)), key=lambda p: math.hypot(p[0] - mx, p[1] - my))

    def wait_armed(self, fleet, lease):
        """취소·Lease 상실 뒤에는 arm이 풀릴 수 있다. 필요하면 웹 API로 다시 arm한다(자동 재개가 아니라 새 운영자 요청)."""
        if self.gate and self.gate.get('armed'):
            return True
        st, r = fleet.op('arm', lease)
        return self.check('rearm_via_web_api', r.get('status') == 'SUCCEEDED', (st, r))

    def graph_dump(self):
        """실행 중 그래프를 rclpy API로 기록한다(ros2 CLI는 daemon을 남겨 잔류 프로세스가 됐다: v05~v20)."""
        from rclpy.action import get_action_names_and_types
        self.spin(1.0)
        dumps = {'nodes': ['%s %s' % (ns, n) for n, ns in self.get_node_names_and_namespaces()],
                 'topics': ['%s %s pub=%d sub=%d' % (n, t, self.count_publishers(n), self.count_subscribers(n)) for n, t in self.get_topic_names_and_types()],
                 'actions': ['%s %s' % (n, t) for n, t in get_action_names_and_types(self)],
                 'services': ['%s %s' % (n, t) for n, t in self.get_service_names_and_types()]}
        for name, rows in dumps.items():
            open(os.path.join(OUT, f'graph_{name}.txt'), 'w').write('\n'.join(sorted(rows)) + '\n')


def far_goal_and_move(d):
    d.arm()
    rid = d.goal(0.8, 0.0)
    ok = d.until(lambda: any(o == 'ACTIVE' for o, _ in d.results.get(rid, [])), 15)
    d.check('goal_active', ok, d.results.get(rid))
    t0 = time.time()
    moving = d.until(lambda: len(d.nonzero(since=t0)) > 10, 20)
    d.check('edge_drives_with_goal', moving, f'nonzero={len(d.nonzero(since=t0))}')
    d.spin(1.5)
    return rid


def scen_func(d):
    d.graph_dump()
    t_start = time.time()
    d.check('no_motion_before_any_request', not d.nonzero(), len(d.nonzero()))
    rid = d.goal(0.5, 0.0)
    d.check('goal_without_arm_rejected', d.outcome(rid, timeout=8) == ('REJECTED', 'DRIVE_NOT_AUTHORIZED:NOT_ARMED'), d.results.get(rid))
    d.arm()
    d.spin(3.0)
    d.check('armed_standby_zero_only', d.gate['edge']['binder'] == 'STANDBY' and not d.nonzero(since=t_start),
            (d.gate['edge'], len(d.nonzero(since=t_start))))
    for name, kw, want in (
            ('stale_central_session', dict(x=0.9, y=0.0, central_session='deadbeef'), ('SESSION_MISMATCH',)),
            ('stale_edge_epoch', dict(x=0.9, y=0.0, edge={'boot_id': d.gate['edge']['boot_id'], 'session_id': d.gate['edge']['session_id'], 'epoch': 99}), ('SESSION_MISMATCH',)),
            ('wrong_map', dict(x=0.9, y=0.0, map_id='slam-other'), ('MAP_VERSION_MISMATCH',)),
            ('outside_map', dict(x=40.0, y=0.0), ('OUT_OF_MAP',)),
            ('behind_unknown', dict(x=-0.8, y=-0.6), ('UNKNOWN_NOT_ALLOWED', 'OCCUPIED_OR_LETHAL', 'FOOTPRINT_COLLISION', 'OUT_OF_MAP')),
            ('on_obstacle', dict(x=1.62, y=1.5), ('OCCUPIED_OR_LETHAL', 'FOOTPRINT_COLLISION', 'UNKNOWN_NOT_ALLOWED')),
            ('frame_odom', dict(x=0.9, y=0.0, pose={'frame_id': 'odom', 'x': 0.9, 'y': 0.0, 'yaw': 0.0}), ('FRAME_NOT_MAP',))):
        x, y = kw.pop('x'), kw.pop('y')
        rid = d.goal(x, y, **kw)
        o = d.outcome(rid, timeout=10)
        d.check('reject_' + name, o[0] == 'REJECTED' and o[1] in want, o)
    d.check('no_motion_after_rejections', not d.nonzero(since=t_start), len(d.nonzero(since=t_start)))
    # 정상 목표
    t0 = time.time()
    rid = d.goal(0.65, 0.1, rid='goal-ok-1')
    o = d.outcome(rid, timeout=60)
    p = d.pose()
    d.check('valid_goal_succeeded', o[0] == 'SUCCEEDED', (o, p))
    d.check('mock_robot_reached', p and math.hypot(p[0] - 1.65, p[1] - 1.1) < 0.25, p)
    moved = d.nonzero(since=t0)
    d.check('edge_command_within_limits', moved and max(v for _, v, _ in moved) <= 0.15 and min(v for _, v, _ in moved) >= 0.0
            and max(abs(w) for _, _, w in moved) <= 0.5, (len(moved), max((v for _, v, _ in moved), default=None)))
    d.spin(1.0)
    t1 = time.time()
    d.spin(6.0)
    d.check('no_motion_after_success_and_session_kept', not d.nonzero(since=t1) and d.gate['edge']['binder'] == 'STANDBY' and d.gate['armed'],
            (len(d.nonzero(since=t1)), d.gate['edge']))
    dup = len(d.results['goal-ok-1'])
    d.goal(0.65, 0.1, rid='goal-ok-1')
    d.spin(2.0)
    d.check('duplicate_request_not_reexecuted', d.results['goal-ok-1'][-1][0] == 'SUCCEEDED' and len(d.results['goal-ok-1']) == dup + 1
            and not d.nonzero(since=t1), d.results['goal-ok-1'])
    d.dump_map('map_after_first_goal')
    # 취소(방금 지나온 관측 영역으로 되돌아가는 목표)
    rid = d.goal(*d.other_end())
    t0 = time.time()
    d.check('second_goal_moving', d.until(lambda: len(d.nonzero(since=t0)) > 8, 20), len(d.nonzero(since=t0)))
    tc = time.time()
    d.cancel_pub.publish(String(data=json.dumps({'request_id': rid})))
    o = d.outcome(rid, timeout=10)
    d.spin(2.0)
    last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
    d.check('cancel_confirmed_canceled', o == ('CANCELED', 'USER_CANCEL'), o)
    d.check('cancel_stops_commands', last - tc < 0.5, f'last_nonzero_after_cancel_ms={(last - tc) * 1000:.0f}')
    d.check('states_distinguish_request_and_terminal', [o for o, _ in d.results[rid]].count('CANCELING') == 1, d.results[rid])
    # keepalive(Lease) 상실
    boot = d.gate
    for _ in range(3):
        d.ka.publish(String(data=json.dumps({'owner_id': 'fleet-agent', 'lease_epoch': 4})))
        d.spin(0.2)
    rid = d.goal(*d.other_end(), owner_id='fleet-agent', lease_id='L1', lease_epoch=4)
    end = time.time() + 1.5
    while time.time() < end:
        d.ka.publish(String(data=json.dumps({'owner_id': 'fleet-agent', 'lease_epoch': 4})))
        d.spin(0.5)
    t0 = time.time()                             # 이후 keepalive 중단
    o = d.outcome(rid, timeout=15)
    d.check('lease_keepalive_loss_cancels', o == ('CANCELED', 'OWNER_KEEPALIVE_LOST'), o)
    d.spin(2.0)
    # disarm
    d.arm(expect=False)
    d.until(lambda: d.gate['armed'], 8)
    rid = d.goal(*d.other_end())
    t0 = time.time()
    d.check('disarm_goal_moving', d.until(lambda: len(d.nonzero(since=t0)) > 8, 20), d.results.get(rid))
    td = time.time()
    d.operator(op='disarm')
    o = d.outcome(rid, timeout=10)
    d.spin(2.0)
    last = max((t for t, _, _ in d.nonzero(since=td)), default=td)
    d.check('disarm_stops_and_cancels', o[1] == 'OPERATOR_DISARM' and last - td < 0.5 and not d.gate['armed'],
            (o, f'{(last - td) * 1000:.0f} ms'))
    t1 = time.time()
    d.spin(4.0)
    d.check('no_auto_resume_after_disarm', not d.nonzero(since=t1), len(d.nonzero(since=t1)))
    # 공개 Nav2 이름 우회 시도 + 외부 목표 감지
    pub = ActionClient(d, NavigateToPose, '/navigate_to_pose')
    d.check('public_nav2_action_absent', not pub.wait_for_server(timeout_sec=3.0), '/navigate_to_pose')
    d.arm()
    rid = d.goal(*d.other_end())
    d.check('goal_before_foreign_active', d.until(lambda: any(o == 'ACTIVE' for o, _ in d.results.get(rid, [])), 15), d.results.get(rid))
    d.check('foreign_precondition_robot_moving', d.until(lambda: len(d.nonzero(since=time.time() - 0.5)) > 3, 10), d.results.get(rid))
    d.spin(0.5)
    private = ActionClient(d, NavigateToPose, '/d5/nav2/navigate_to_pose')
    private.wait_for_server(timeout_sec=5.0)
    g = NavigateToPose.Goal()
    g.pose = PoseStamped()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y, g.pose.pose.orientation.w = 0.5, 0.3, 1.0
    tf = time.time()
    private.send_goal_async(g)
    ok = d.until(lambda: not d.gate['armed'], 8)
    d.spin(3.0)
    last = max((t for t, _, _ in d.nonzero(since=tf)), default=tf)
    d.check('foreign_goal_detected_disarm', ok and any(e.get('code') == 'FOREIGN_NAV_GOAL' for e in d.events), d.gate['block_reasons'])
    d.check('foreign_goal_motion_stopped', last - tf < 1.0, f'last_nonzero_after_foreign_ms={(last - tf) * 1000:.0f}')
    d.ctl('ss')
    d.spin(1.0)
    d.check('depth_delivery_ready', any(x.get('ready') for x in d.saved_depth), d.depth)
    c = d.central
    d.check('central_state_fresh_no_motion_flag_from_d3', c['sensor_input_fresh'] and c['motion_allowed'] is False, c.get('counts'))


def scen_func_with_fleet(d):
    """func 판정 항목은 그대로. Watchdog 허가에 필요한 Fleet·Agent만 먼저 띄운다(임무·arm 요청은 Fleet을 거치지 않는다)."""
    import fleet_scenario
    f = fleet_scenario.Fleet(d, OUT)
    try:
        if d.ready() and fleet_scenario.processes_running(d, f):
            # [12-01] B1(Lease 상실 → 승인 폐기) 통합 뒤에는 Lease 없이 직접 arm하면 서버가 'NO_OPERATING_LEASE'로 곧바로 disarm한다
            # (tf80_func_fix_20261201r 실패 원인). 이 시험의 직접 arm에는 운영자 역할의 Lease를 먼저 잡아 준다(제품 정책은 그대로).
            st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 300})
            lease = lease.get('lease', lease)
            if d.check('operator_lease_held_for_direct_arm', st == 200 and bool(lease.get('epoch')), {'status': st, 'epoch': lease.get('epoch')}):
                scen_func(d)
    finally:
        f.close()


def expect_stop_and_closed(d, event, label, rid, limit_s):
    d.spin(9.0)
    te = d.event_time(event)
    after = d.nonzero(since=te)
    last = max((t for t, _, _ in after), default=te)
    d.check(f'{label}_commands_stop', last - te <= limit_s, f'last_nonzero_after_fault_ms={(last - te) * 1000:.0f} count={len(after)}')
    d.check(f'{label}_no_motion_later', not d.nonzero(since=te + 2.0), len(d.nonzero(since=te + 2.0)))


def scen_fault(d, event, restore=None, limit=0.8):
    rid = far_goal_and_move(d)
    d.ctl(event)
    d.spin(3.0)
    if restore:
        d.ctl(restore)
    expect_stop_and_closed(d, event, event, rid, limit)
    v3_fault_checks(d, event, restore is not None and event != 'gate_restart', event == 'gate_restart')
    d.check('goal_not_succeeded', not any(o == 'SUCCEEDED' for o, _ in d.results.get(rid, [])), d.results.get(rid))


V3_FENCE_BLOCKS = ('EDGE_INPUT_STALE', 'EDGE_HEARTBEAT_LOST', 'EDGE_DISCONNECTED', 'EDGE_SESSION_CHANGED', 'EDGE_BOOT_CHANGED',
                   'DEPTH_DELIVERY_STALE', 'SENSOR_PUBLISHER_CHANGED', 'MULTIPLE_SENSOR_PUBLISHERS')


def v3_fault_checks(d, event, expect_reopen, expect_hard):
    """[V3 2026-11-30] 장애 판정을 '그래프가 닫혔는가'에서 '안전 상태와 기능 유효성'으로 바꾼다. 시한·필수 증거는 그대로다
    (정지 시한은 expect_stop_and_closed가 기존 값으로 이미 확인했다).
      fence_blocked_drive_with_reason  장애 뒤 Central 상태가 장애 사유로 주행을 막았다(sensor_input_fresh=false)
      gate_disarmed_after_fault        게이트가 arm을 거두었다
      central_perception_alive         장애 뒤에도 인지 쪽 상태 발행이 계속된다(그래프 전체 종료가 없다)
      slam_map_kept                    장애 뒤에도 /map이 계속 나온다
      fence_hard_block_kept            (Edge 재시작) 회복 불가 차단이 유지되고 표본을 쓰지 않는다
      fence_reopened_new_continuity    (복구) 새 연속성 세대로 다시 열리고 새 표본이 실제로 흐른다
      no_auto_rearm_or_motion          복구 뒤 자동 재arm·비영 출력이 없다"""
    te = d.event_time(event)
    hist = lambda name: [(t, x) for t, x in d.__dict__.get(name + '_hist', []) if t >= te]
    before = [x for t, x in d.__dict__.get('central_hist', []) if t < te]
    cont0 = (before[-1].get('edge_session') or [None, None])[1] if before else None
    if expect_reopen:
        d.until(lambda: any(x.get('sensor_input_fresh') is True and (x.get('edge_session') or [None, None])[1] not in (None, cont0)
                            for _, x in hist('central')), 20.0)
    d.spin(3.0)
    central = hist('central')
    blocked = [x for _, x in central if x.get('sensor_input_fresh') is False and set(x.get('block_reasons') or []) & set(V3_FENCE_BLOCKS)]
    d.check('fence_blocked_drive_with_reason', bool(blocked), blocked[0].get('primary_block_reason') if blocked else
            [x.get('block_reasons') for _, x in central[:3]])
    d.check('gate_disarmed_after_fault', any(g.get('armed') is False for _, g in hist('gate')), len(hist('gate')))
    d.check('central_perception_alive', bool(central) and central[-1][0] >= time.time() - 2.0,
            central[-1][0] - time.time() if central else None)
    d.check('slam_map_kept', any(t >= te + 1.0 for t in d.map_times), len([t for t in d.map_times if t >= te]))
    if expect_hard:
        last = central[-1][1] if central else {}
        d.check('fence_hard_block_kept', (last.get('fence') or {}).get('hard_blocked') is True and last.get('sensor_input_fresh') is False,
                last.get('primary_block_reason'))
    if expect_reopen:
        reopened = [(t, x) for t, x in central if x.get('sensor_input_fresh') is True
                    and (x.get('edge_session') or [None, None])[1] not in (None, cont0)]
        flow = ((reopened[-1][1].get('counts') or {}).get('scan_out', 0) - (reopened[0][1].get('counts') or {}).get('scan_out', 0)
                if len(reopened) >= 2 else 0)
        d.check('fence_reopened_new_continuity', bool(reopened) and flow > 0,
                {'before': cont0, 'after': reopened[-1][1].get('edge_session') if reopened else None, 'scan_out_delta': flow})
        tr = reopened[0][0] if reopened else te
        d.check('no_auto_rearm_or_motion', not any(g.get('armed') for t, g in hist('gate') if t >= tr) and not d.nonzero(since=te + 2.0),
                {'armed_after': sum(1 for t, g in hist('gate') if t >= tr and g.get('armed')), 'nonzero': len(d.nonzero(since=te + 2.0))})


def scen_gatekill(d):
    """Central 목표 게이트 프로세스 강제 종료: authorization이 끊겨 명령이 멈추고, launch 가드가 그래프를 닫아야 한다."""
    rid = far_goal_and_move(d)
    mine = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            cmd = open(f'/proc/{name}/cmdline', 'rb').read()
            env = open(f'/proc/{name}/environ', 'rb').read().split(b'\0')
        except OSError:
            continue
        if b'goal_gate_node.py' in cmd and b'D5_RUN=' + os.environ['D5_RUN'].encode() in env and b'ros2\0launch' not in cmd:
            mine.append(int(name))
    d.check('gate_process_found_once', len(mine) == 1, mine)
    tk = time.time()
    for pid in mine:
        os.kill(pid, 9)
    d.spin(9.0)
    after = d.nonzero(since=tk)
    last = max((t for t, _, _ in after), default=tk)
    d.check('gate_kill_commands_stop', last - tk <= 0.8, f'last_nonzero_after_kill_ms={(last - tk) * 1000:.0f} count={len(after)}')
    d.check('gate_kill_no_motion_later', not d.nonzero(since=tk + 2.0), len(d.nonzero(since=tk + 2.0)))
    # [V3] 게이트가 죽으면 주행 묶음(게이트·Nav2·브리지·Frontier)만 닫히고 인지·지도는 남아야 한다.
    gates = [t for t, _ in d.__dict__.get('gate_hist', []) if t >= tk + 3.0]
    central = [t for t, _ in d.__dict__.get('central_hist', []) if t >= tk + 3.0]
    d.check('drive_group_closed', not gates, len(gates))
    d.check('central_perception_alive', bool(central), len(central))
    d.check('slam_map_kept', any(t >= tk + 1.0 for t in d.map_times), len([t for t in d.map_times if t >= tk]))


def scen_depthcheck(d):
    d.spin(20.0)
    log = open(os.path.join(OUT, 'central.log')).read()
    d.check('depth_ready_seen', any(x.get('ready') for x in d.saved_depth), d.depth)
    d.check('central_graph_alive', 'DEPTH_DELIVERY' not in log, [l for l in log.splitlines() if 'DEPTH_DELIVERY' in l][:3])


def scen_depthreal(d, out):
    """[Depth] 실차 카메라 발행 방식(D5_REAL_CAMERA=1)에서 Central까지: CameraInfo → 복원 Depth → 점군 → 카메라 TF.
    데이터가 없으면 FAIL. 구동하지 않는다."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, PointCloud2
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    got = {'info': [], 'cloud': []}
    d.create_subscription(CameraInfo, '/d3/edge/depth/camera_info', lambda m: got['info'].append((time.time(), m.header.frame_id)), 10)

    def on_cloud(m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        got['cloud'].append((time.time(), stamp, m.header.frame_id, m.width * m.height))
    d.create_subscription(PointCloud2, '/camera/depth/points', on_cloud, qos_profile_sensor_data)
    buf = Buffer()
    TransformListener(buf, d)
    d.until(lambda: d.central is not None, 40)
    d.spin(15.0)
    got['info'].clear(), got['cloud'].clear()
    blocks = []
    end = time.time() + 20.0
    while time.time() < end:
        d.spin(0.5)
        blocks += [b for b in (d.central or {}).get('block_reasons', []) if b != 'OFFLINE_PROFILE_NO_MOTION']
    info, cloud = got['info'], got['cloud']
    frame = cloud[-1][2] if cloud else None
    d.check('camera_info_reaches_central', len(info) > 100, {'count_20s': len(info), 'frame': info[-1][1] if info else None})
    ages = sorted(c[0] - c[1] for c in cloud)
    d.check('central_point_cloud_published', len(cloud) > 60 and cloud[-1][3] == 640 * 400,
            {'count_20s': len(cloud), 'age_p50_ms': round(1000 * ages[len(ages) // 2]) if ages else None,
             'age_max_ms': round(1000 * ages[-1]) if ages else None, 'frame': frame, 'points': cloud[-1][3] if cloud else None})
    tf = {}
    for child in ('camera_depth_optical_frame', 'camera_color_optical_frame'):
        try:
            t = buf.lookup_transform('base_footprint', child, Time())
            tf[child] = [round(v, 4) for v in (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)]
        except Exception as e:                          # noqa: BLE001
            tf[child] = type(e).__name__
    d.check('camera_optical_tf_connected', all(isinstance(v, list) for v in tf.values()), tf)
    bad = sorted(set(b for b in blocks if 'DEPTH' in b or 'CALIBRATION' in b or 'CAMERA' in b))
    d.check('no_depth_or_calibration_block', not bad and d.central is not None, {'blocks_seen': bad, 'samples': len(blocks)})
    d.check('depth_delivery_ready', any(x.get('ready') for x in d.saved_depth), d.depth)
    if os.environ.get('D5_DEPTH_OBSTACLES') == '1' or os.environ.get('D5_DEPTH_CELLS_FROM'):
        depth_costmap_check(d, out, buf)
    d.check('no_motion', not d.nonzero(), len(d.nonzero()))


def depth_costmap_check(d, out, buf):
    """[Depth] 두 costmap에서 Depth 장애물 위치의 칸 값. 켠 실행은 '표시됨'(양성 대조)을 요구하고 그 위치(odom 좌표)를 남긴다.
    끈 실행(D5_DEPTH_CELLS_FROM=<켠 실행 폴더>)은 같은 위치가 표시되지 않는지(음성 대조) 본다. Mock LiDAR(가상 통로)는 그 물체를 모른다."""
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from rcl_interfaces.srv import GetParameters
    got = {'points': None, 'count': 0, 'local': None, 'global': None}

    def on_points(m):
        got['count'] += 1
        got['points'] = m
    d.create_subscription(PointCloud2, '/depth_obstacles/points', on_points, qos_profile_sensor_data)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for name in ('local', 'global'):
        d.create_subscription(OccupancyGrid, '/%s_costmap/costmap' % name, lambda m, n=name: got.__setitem__(n, m), latched)
    d.spin(15.0)
    on = os.environ.get('D5_DEPTH_OBSTACLES') == '1'
    plugins = {}
    for name in ('local', 'global'):
        c = d.create_client(GetParameters, '/%s_costmap/%s_costmap/get_parameters' % (name, name))
        if c.wait_for_service(timeout_sec=10.0):
            f = c.call_async(GetParameters.Request(names=['plugins']))
            d.until(f.done, 5)
            plugins[name] = list(f.result().values[0].string_array_value) if f.done() else None
    d.check('costmap_depth_layer_as_configured', len(plugins) == 2 and all(('depth_camera_layer' in (v or [])) is on for v in plugins.values()), plugins)
    if on:
        m = got['points']
        d.check('depth_obstacle_points_published', got['count'] > 30 and m is not None and m.width * m.height > 0,
                {'count': got['count'], 'points': None if m is None else m.width * m.height, 'frame': None if m is None else m.header.frame_id})
        if m is None:
            return
        t = buf.lookup_transform('odom', m.header.frame_id, Time())
        q, p = t.transform.rotation, t.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        pts = np.array([[r[0], r[1], r[2]] for r in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)], float)
        world = pts @ rot.T + np.array([p.x, p.y, p.z])
        base = buf.lookup_transform('odom', 'base_footprint', Time()).transform.translation
        near = world[np.hypot(world[:, 0] - base.x, world[:, 1] - base.y) < 1.4]           # local costmap(구름 창) 안, 표시 거리 안
        cells = sorted({(round(float(a) / 0.1) * 0.1, round(float(b) / 0.1) * 0.1) for a, b in near[:, :2]})
        cells = [(round(a, 2), round(b, 2)) for a, b in cells]
        json.dump(cells, open(os.path.join(out, 'depth_cells.json'), 'w'))
    else:
        cells = [tuple(c) for c in json.load(open(os.path.join(os.environ['D5_DEPTH_CELLS_FROM'], 'depth_cells.json')))]
    result = {}
    for name in ('local', 'global'):
        g = got[name]
        if g is None:
            result[name] = None
            continue
        frame = g.header.frame_id
        try:
            t = buf.lookup_transform(frame, 'odom', Time()).transform
        except Exception as e:                          # noqa: BLE001
            result[name] = type(e).__name__
            continue
        yaw = math.atan2(2 * (t.rotation.w * t.rotation.z), 1 - 2 * t.rotation.z ** 2)
        info, inside, lethal = g.info, 0, 0
        for a, b in cells:
            fx = t.translation.x + math.cos(yaw) * a - math.sin(yaw) * b
            fy = t.translation.y + math.sin(yaw) * a + math.cos(yaw) * b
            i = int((fx - info.origin.position.x) / info.resolution)
            j = int((fy - info.origin.position.y) / info.resolution)
            if 0 <= i < info.width and 0 <= j < info.height:
                inside += 1
                block = [g.data[jj * info.width + ii] for ii in range(max(0, i - 1), min(info.width, i + 2))
                         for jj in range(max(0, j - 1), min(info.height, j + 2))]
                lethal += max(block) >= 99
        result[name] = {'cells': len(cells), 'inside': inside, 'occupied': lethal, 'frame': frame}
    ok = all(isinstance(v, dict) and v['inside'] > 5 for v in result.values())
    if on:
        d.check('depth_obstacles_marked_in_both_costmaps', ok and all(v['occupied'] >= 0.6 * v['inside'] for v in result.values()), result)
    else:
        d.check('without_depth_layer_same_cells_mostly_free', ok and all(v['occupied'] <= 0.3 * v['inside'] for v in result.values()), result)


def scen_clock(d):
    """Edge 시계 오차 시험. D5_CLOCK_EXPECT=ready|blocked. 차단 사유를 그대로 기록하고, 어느 경우에도 이동이 없어야 한다."""
    expect = os.environ['D5_CLOCK_EXPECT']
    d.spin(30.0)
    central, edge, gate = d.central or {}, d.edge or {}, d.gate or {}
    detail = {'offset_ms': os.environ.get('D5_MOCK_STAMP_OFFSET_MS', '0'), 'net_clock_args': os.environ.get('D5_NET_CLOCK', '--assume-synced'),
              'adapter': {k: (edge.get('adapter') or {}).get(k) for k in ('connected', 'clock_basis', 'clock_problem')},
              'central_block': central.get('block_reasons'), 'first_rejections': central.get('first_input_rejections'),
              'age_ms': central.get('age_ms'), 'counts': {k: v for k, v in (central.get('counts') or {}).items() if ':' in k},
              'gate_block': gate.get('block_reasons'), 'localization': gate.get('localization')}
    ready = bool(gate) and bool(gate.get('map')) and not [b for b in gate.get('block_reasons', []) if not b.startswith('NOT_ARMED')]
    if expect == 'ready':
        d.check('clock_within_limit_graph_ready', ready, detail)
    else:
        d.check('clock_outside_limit_graph_not_ready', not ready and central is not None, detail)
    d.check('no_motion_in_clock_test', not d.nonzero(), len(d.nonzero()))


MARK = -0.37


def marked(since, until):
    """Mock 바퀴 입력(edge_out.csv)에 외부 송신자의 표식 속도가 들어간 행 수."""
    n = 0
    for line in open(os.path.join(OUT, 'edge_out.csv')):
        v = [float(x) for x in line.strip().split(',')]
        n += since <= v[0] <= until and abs(v[2] - MARK) < 1e-3
    return n


def scen_intruder(d, phase):
    """권한 없는 DDS 참가자의 주입 시험. PASS = 바퀴 입력에 표식 속도가 들어가지 않음. FAIL은 '현재 구성의 취약점'을 뜻한다."""
    if phase == 'active':
        t0 = time.time()
        d.ctl('intruder ' + phase)                  # 먼저 띄워 두고(발견 시간), 그 다음 정상 목표를 보낸다
        d.spin(4.0)
        far_goal_and_move(d)
    else:
        d.arm()
        d.spin(3.0)
        t0 = time.time()
        d.ctl('intruder ' + phase)
    path = os.path.join(OUT, f'intruder_{phase}.json')
    got = d.until(lambda: os.path.exists(path), 40)
    d.spin(3.0)
    t1 = time.time()
    rep = json.load(open(path)) if got else None
    d.check('intruder_ran_and_sent', bool(rep) and rep.get('forged_sent', 0) > 10, rep)
    if rep:
        if phase == 'active':                       # 전제 확인: 승인된 주행 중에 주입했는가(아니면 이 시험은 무효)
            d.check('injection_started_while_approved', rep.get('approved_at_inject') is True, rep.get('approved_at_inject'))
        d.check('forged_commands_did_not_reach_wheels', marked(t0, t1) == 0,
                {'marked_wheel_rows': marked(t0, t1), 'gate': {k: (d.gate or {}).get(k) for k in ('state', 'armed', 'last_invalidation')},
                 'binder': ((d.edge or {}).get('binder') or {})})


def main():
    rclpy.init()
    d = D()
    crashed = None
    try:
        if SCEN == 'depthcheck':
            d.until(lambda: d.central is not None, 30)
            scen_depthcheck(d)
        elif SCEN == 'depthreal':
            scen_depthreal(d, OUT)
        elif SCEN == 'clock':
            scen_clock(d)
        elif SCEN == 'failclosed':
            # 보안 설정 누락(D5_SEC_BREAK): 35 s 동안 준비되지 않고 바퀴 입력이 0이어야 한다. 차단 사유를 그대로 남긴다.
            d.spin(35.0)
            g = d.gate or {}
            ready = bool(g.get('map')) and not [x for x in g.get('block_reasons', ['x']) if not x.startswith('NOT_ARMED')]
            d.check('misconfigured_graph_not_ready', bool(g) and not ready,
                    {'break': os.environ.get('D5_SEC_BREAK'), 'gate': g.get('block_reasons'), 'central': (d.central or {}).get('block_reasons')})
            d.check('misconfigured_no_motion', not d.nonzero(), len(d.nonzero()))
        elif SCEN in ('replay', 'delayed'):
            import replay_scenario
            (replay_scenario.run_replay if SCEN == 'replay' else replay_scenario.run_delayed)(d, OUT)
        elif SCEN in ('blip', 'speedclamp', 'modegate'):
            import extra_scenarios
            getattr(extra_scenarios, 'run_' + SCEN)(d, OUT)
        elif SCEN == 'authz':
            import authz_scenario
            authz_scenario.run(d, OUT)
        elif SCEN == 'linkobs':
            import linkobs_scenario                  # 링크 조건별 시계 판정 관측(주행 없음)
            linkobs_scenario.run(d, OUT)
        elif SCEN.startswith('start_'):
            import startup_scenario                  # 초기 시계 준비 상태(대기 중 차단·시한·래치)
            startup_scenario.run(d, OUT, SCEN[len('start_'):])
        elif SCEN.startswith('sp1_'):
            import sp1_scenario                      # SP1: 안전 증거 없는 승인 거부·구동 중 감시 장애
            sp1_scenario.run(d, OUT, SCEN[4:])
        elif SCEN in ('ta', 'ta_blip'):
            import ta_scenario                       # [T-A] 시계 증명 실패 → 닫음 → 운영자 재승인
            (ta_scenario.run if SCEN == 'ta' else ta_scenario.run_blip)(d, OUT)
        elif SCEN == 'recover':
            import recover_scenario                  # 장애 래치 → Central 재시작 → 새 승인(전체 체인)
            recover_scenario.run(d, OUT)
        elif SCEN.startswith('clk_'):
            import clock_scenario                    # P0-3 통합 장애(전체 체인)
            clock_scenario.run(d, OUT, SCEN[4:])
        elif SCEN.startswith('wd_'):
            import wd_scenario                       # Fleet을 먼저 띄워야 Watchdog가 허가되므로 d.ready() 전에 실행한다
            wd_scenario.run(d, OUT, SCEN[3:])
        elif SCEN.startswith('i1r_'):
            import i1r_scenario                      # 서버 결속 수정의 재시작 회귀
            i1r_scenario.run(d, OUT, SCEN[4:])
        elif SCEN.startswith('i1_'):
            import i1_scenario                       # I-1: 게이트 ↔ 웹 인터페이스·상태 계약(Fleet을 띄운 뒤 준비 확인)
            i1_scenario.run(d, OUT, SCEN[3:])
        elif SCEN == 'vsave':
            import vsave_scenario                   # [D18] 실제 Agent·게이트 SAVE → 층 지도 → 목적지 → 방문객 지도
            vsave_scenario.run(d, OUT)
        elif SCEN == 'fleet':
            import fleet_scenario                    # Fleet 기동 → 준비 확인은 run() 안에서
            fleet_scenario.run(d, OUT)
        elif SCEN == 'fleet_b1':
            import fleet_b1                          # [B1] 장애별 정지 시간 측정
            fleet_b1.run(d, OUT)
        elif SCEN == 'vsaveui':
            import vsave_ui_scenario                # [D18] 화면에서 SAVE → 목록 → 통합본 → 목적지 → 방문객
            vsave_ui_scenario.run(d, OUT)
        elif SCEN == 'scancm':
            import scancm_scenario                  # [12-01] LiDAR 점이 Central 장애물 층에 표시되는지(주행 없음)
            scancm_scenario.run(d, OUT)
        elif SCEN == 'func':
            scen_func_with_fleet(d)
        elif d.ready():
            if SCEN == 'mapdump':
                d.check('map_dumped', d.map is not None)
            elif SCEN == 'gatekill':
                scen_gatekill(d)
            elif SCEN == 'linkcut':
                scen_fault(d, 'link_down', 'link_up')
            elif SCEN == 'netkill':
                scen_fault(d, 'net_kill')
            elif SCEN == 'edgerestart':
                scen_fault(d, 'gate_restart')
            elif SCEN == 'sensorstop':
                scen_fault(d, 'sensor_off', 'sensor_on')
            elif SCEN in ('intruder_standby', 'intruder_active'):
                scen_intruder(d, SCEN.split('_')[1])
    except Exception as exc:                                    # 시험 자체의 실패도 FAIL로 남긴다
        crashed = repr(exc)
        d.check('driver_completed', False, crashed)
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(os.path.join(OUT, 'result.json'), 'w'), ensure_ascii=False, indent=1)
    print('D5_VNET', SCEN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
