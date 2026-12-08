"""D5 Central 목표 게이트 ROS 2 노드 — goal_gate_core.GoalGate의 판단을 Nav2·D3·웹 입출력에 연결한다.

인터페이스(모두 Central-local 도메인)
  입력  /d3/central/state(String JSON, D3 ingress) · /d5/edge/state(String JSON, central_local) · /map · /global_costmap/costmap
        TF map→base_footprint · /amcl_pose · /odom_nav2 · /d5/goal/request · /d5/goal/cancel · /d5/goal/keepalive · /d5/operator/request
  출력  /d5/gate/status(5 Hz, TRANSIENT_LOCAL) · /d5/gate/events · /d5/goal/result · /d5/gate/authority(20 Hz) ·
        /d5/operator/edge(Edge 세션 열기 요청) · /explore/resume(Bool)
  Action  클라이언트: /d5/nav2/navigate_to_pose(Nav2, launch에서 이 이름으로 remap) · compute_path_to_pose
          서버: /d5/gate/frontier/navigate_to_pose(explore_lite가 이 이름으로 remap)
Nav2 우회 방지: launch가 Nav2의 /navigate_to_pose·/goal_pose를 비공개 이름으로 바꾸고, 게이트가 보내지 않은 목표가 비공개 서버에서
      활성이면 외부 목표로 보고 취소 + 권한 해제. 로컬 그래프에 접근한 프로세스를 인증하는 수단은 아니다(R-8).
시간: TF 나이는 ROS 시계(use_sim_time이면 sim 시계), 메시지 신선도·제한시간은 단조 시계.
"""
import hashlib
import json
import signal
import os
import math
import subprocess
import time
import uuid
from pathlib import Path
import sys

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError  # noqa: E402
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions  # [V3f]
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID

sys.path.insert(0, str(Path(__file__).resolve().parent))
from goal_gate_core import (Grid, GoalGate, MapInfo, Policy, Request, grid_version)   # noqa: E402
import safety_profile                                                                 # noqa: E402

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
REL20 = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
TERMINAL = ('SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'INVALIDATED')
NAV_STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GateNode(Node):
    def __init__(self):
        super().__init__('d5_goal_gate')
        d = self.declare_parameter
        self.map_mode = d('map_mode', 'live').value                    # live(SLAM) | saved(AMCL)
        self.saved_map_id = d('map_id', '').value
        self.saved_map_version = d('map_version', '').value
        self.log_path = d('log_path', '').value
        self.save_dir = d('save_dir', '').value
        # SP1: 필수 안전 증거는 프로파일 하나가 정한다. 지정하지 않으면 real_drive(가장 엄격), 모르는 이름이면 시작 실패.
        # 예전 require_safety_status·require_clock_sync 매개변수는 읽지 않는다(넘겨도 필수 항목을 뺄 수 없다).
        profile = str(d('safety_profile', safety_profile.DEFAULT_PROFILE).value)
        policy = Policy(robot_radius=float(d('robot_radius', 0.18).value),
                        central_age_max=float(d('central_age_max', 1.0).value),
                        localization_age_max=float(d('localization_age_max', 1.0).value), profile=profile)
        self.gate = GoalGate(policy)
        # [V3e 2026-11-30] 상태 전이 사건 기록: 일련번호·게이트 시각을 상태를 바꾼 같은 콜백 안에서 붙인다(단일 스레드 실행기라 순서가 섞이지 않는다).
        self.event_seq = 0
        self.last_authority = None
        self.boot = os.urandom(6).hex()       # [V3e] 이 게이트 프로세스 식별(사건 순서는 같은 boot 안에서만 비교한다)
        self.central = None
        self.central_rx = 0.0
        self.edge = None
        self.edge_rx = 0.0
        self.map_grid = None
        self.map_hash = ''
        self.saved_hash0 = ''
        self.costmap = None
        self.amcl = None
        self.localization_confirmed = False
        self.odom_rx = 0.0
        self.still_since = None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav_handles = {}               # token → goal handle
        self.cancel_wanted = set()
        self.own_ids = set()
        self.own_recent = []                # 분산 Watchdog 하트비트에 선언할 '이 게이트가 보낸' Nav2 목표 UUID(최근 20개)
        self.frontier_waiters = {}          # request_id → Future
        self.cancel_waiters = []            # (handle, Future, 마감 시각): 클라이언트의 취소를 기다리는 Frontier 목표
        self.explore_initialized = False
        self.replay = []
        self.save_proc = None
        self.last_save = None
        self.last_events = []

        self.create_subscription(String, '/d3/central/state', self.on_central, TL)
        self.create_subscription(String, '/d5/edge/state', self.on_edge, 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, TL)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, TL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, TL)
        self.create_subscription(Odometry, '/odom_nav2', self.on_odom, REL20)
        self.create_subscription(String, '/d5/goal/request', self.on_request, REL20)
        self.create_subscription(String, '/d5/goal/cancel', self.on_cancel, REL20)
        self.create_subscription(String, '/d5/goal/keepalive', self.on_keepalive, REL20)
        self.create_subscription(String, '/d5/operator/request', self.on_operator, REL20)
        self.create_subscription(GoalStatusArray, '/d5/nav2/navigate_to_pose/_action/status', self.on_nav_status, TL)
        self.status_pub = self.create_publisher(String, '/d5/gate/status', TL)
        self.event_pub = self.create_publisher(String, '/d5/gate/events', REL20)
        self.result_pub = self.create_publisher(String, '/d5/goal/result', REL20)
        self.auth_pub = self.create_publisher(String, '/d5/gate/authority', 1)
        self.edge_op_pub = self.create_publisher(String, '/d5/operator/edge', REL20)
        self.explore_pub = self.create_publisher(Bool, '/explore/resume', REL20)
        self.nav = ActionClient(self, NavigateToPose, '/d5/nav2/navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.cancel_all_cli = self.create_client(CancelGoal, '/d5/nav2/navigate_to_pose/_action/cancel_goal')
        self.frontier_server = ActionServer(self, NavigateToPose, '/d5/gate/frontier/navigate_to_pose',
                                            execute_callback=self.execute_frontier,
                                            goal_callback=lambda _g: GoalResponse.ACCEPT,
                                            cancel_callback=self.cancel_frontier)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=steady)
        self.create_timer(0.2, self.publish_status, clock=steady)

    # ---- 상태 입력 ----
    def on_central(self, m):
        try:
            self.central, self.central_rx = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_edge(self, m):
        try:
            self.edge, self.edge_rx = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def _grid(self, m):
        data = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        return Grid(float(m.info.resolution), float(m.info.origin.position.x), float(m.info.origin.position.y), data)

    def on_map(self, m):
        if m.header.frame_id != 'map' or abs(quat_yaw(m.info.origin.orientation)) > 1e-6:
            self.map_grid = None            # 회전된 원점 지도는 지원하지 않는다(격자 계산이 틀어진다)
            return
        self.map_grid = self._grid(m)
        self.map_hash = grid_version(self.map_grid)

    def on_costmap(self, m):
        if m.header.frame_id == 'map':
            self.costmap = self._grid(m)

    def on_amcl(self, m):
        c = m.pose.covariance
        self.amcl = {'var_x': c[0], 'var_y': c[7], 'var_yaw': c[35], 'rx': time.monotonic()}

    def on_odom(self, m):
        now = time.monotonic()
        self.odom_rx = now
        v, w = m.twist.twist.linear, m.twist.twist.angular
        if math.hypot(v.x, v.y) < 0.01 and abs(w.z) < 0.02:
            self.still_since = self.still_since or now
        else:
            self.still_since = None

    def localization(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return {'ok': False, 'reason': 'NO_MAP_TF', 'age_s': 1e9, 'pose': None}
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        tr = t.transform
        pose = [round(tr.translation.x, 4), round(tr.translation.y, 4), round(quat_yaw(tr.rotation), 4)]
        if age > self.gate.p.localization_age_max or age < -1.5:
            return {'ok': False, 'reason': 'TF_STALE', 'age_s': round(age, 3), 'pose': pose}
        if self.map_mode == 'saved':
            a = self.amcl
            if a is None:
                return {'ok': False, 'reason': 'NO_INITIAL_POSE', 'age_s': age, 'pose': pose}
            # AMCL 공분산 [m², rad²]: 입자가 넓게 퍼져 있으면 위치 미확정
            if a['var_x'] > 0.25 or a['var_y'] > 0.25 or a['var_yaw'] > 0.20:
                self.localization_confirmed = False
                return {'ok': False, 'reason': 'COVARIANCE_HIGH', 'age_s': age, 'pose': pose}
            if not self.localization_confirmed:
                return {'ok': False, 'reason': 'UNCONFIRMED', 'age_s': age, 'pose': pose}
        return {'ok': True, 'reason': 'OK', 'age_s': round(max(age, 0.0), 3), 'pose': pose}

    def state(self):
        now = time.monotonic()
        c, e = self.central, self.edge
        central = None if c is None else {
            'session': c.get('central_session'), 'edge_session': c.get('edge_session'), 'edge_boot': c.get('edge_boot_id'),
            'blocks': c.get('block_reasons', []), 'sensor_fresh': c.get('sensor_input_fresh') is True,
            'age_s': now - self.central_rx}
        edge = None
        if e is not None:
            b = e.get('binder') or {}
            hb_age = b.get('edge_heartbeat_age_s')
            age = now - self.edge_rx
            made = e.get('t_mono')          # central_net이 상태를 만든 시각(같은 호스트 단조 시계). 재게시된 옛 상태는 나이가 그대로 든다
            if type(made) in (int, float):
                age = max(age, now - made)
            # 하트비트 나이는 숫자이고 0 이상 0.5 s 미만일 때만 연결(Agent 보고와 같은 계약). 음수·NaN·±Infinity·문자열·불리언·없음은 끊김.
            edge = {'link': e.get('link_connected') is True and type(hb_age) in (int, float) and 0 <= hb_age < 0.5,
                    'age_s': age, 'binder': b.get('binder_state'), 'binder_reason': b.get('binder_reason'),
                    'boot_id': b.get('edge_boot_id'), 'fault_epoch': b.get('edge_fault_epoch'),
                    'edge_state': b.get('edge_state'), 'writer_fault': e.get('writer_fault') or {},
                    'safety': e.get('safety'), 'clock': e.get('clock_gate'), 'watchdog': e.get('watchdog'),
                    'edge_gate_watch': e.get('edge_gate_watch'), 'declared': e.get('declared'), 'sim_clock': e.get('sim_clock')}
        info = None
        if self.map_grid is not None and c is not None:
            if self.map_mode == 'live':
                info = MapInfo('slam-' + str(c.get('central_session'))[:12], 'live', self.map_grid, True, self.map_hash)
            else:
                self.saved_hash0 = self.saved_hash0 or self.map_hash
                version = self.saved_map_version if self.map_hash == self.saved_hash0 else 'CONTENT_CHANGED'
                if version == 'CONTENT_CHANGED':
                    self.localization_confirmed = False
                info = MapInfo(self.saved_map_id, version, self.map_grid, False, self.map_hash)
        motion = {'odom_age_s': now - self.odom_rx if self.odom_rx else 1e9,
                  'stationary_s': now - self.still_since if self.still_since else 0.0}
        return {'sim_time': bool(self.get_parameter('use_sim_time').value),
                'central': central, 'edge': edge, 'map': info, 'costmap': self.costmap,
                'localization': self.localization(), 'motion': motion}

    # ---- 요청 입력 ----
    def _json(self, m):
        try:
            d = json.loads(m.data)
            return d if isinstance(d, dict) else None
        except ValueError:
            return None

    def on_request(self, m):
        d = self._json(m)
        if d is None:
            return
        try:
            req = Request.parse(d)
        except ValueError as exc:
            self.run([('result', str(d.get('request_id'))[:80], 'REJECTED', str(exc))])
            return
        self.gate.s = self.state()
        self.run(self.gate.request(req, time.monotonic()))

    def on_cancel(self, m):
        d = self._json(m)
        if d and isinstance(d.get('request_id'), str):
            self.run(self.gate.cancel(d['request_id'], 'USER_CANCEL', time.monotonic()))

    def on_keepalive(self, m):
        d = self._json(m)
        if d and isinstance(d.get('owner_id'), str):
            self.gate.keep_alive(d['owner_id'], d.get('lease_epoch'), time.monotonic())

    def on_operator(self, m):
        d = self._json(m)
        if d is None:
            return
        op, now = d.get('op'), time.monotonic()
        self.gate.s = self.state()
        if op == 'arm':
            self.run(self.gate.arm_request(str(d.get('operator', 'unknown'))[:40], d.get('central_session'), now))
        elif op == 'disarm':
            self.run(self.gate.disarm('OPERATOR_DISARM', now))
        elif op == 'mapping':
            self.run(self.gate.mapping_op(d.get('action'), now))
        elif op == 'save':
            self.save_map(str(d.get('name', 'map')))
        elif op == 'confirm_localization':
            loc = self.localization()
            if loc['reason'] in ('UNCONFIRMED', 'OK') and d.get('map_id') == self.saved_map_id:
                self.localization_confirmed = True
                self.run([('event', {'type': 'localization_confirmed', 'pose': loc['pose']})])
            else:
                self.run([('event', {'type': 'localization_rejected', 'code': loc['reason']})])

    # ---- 지도 저장 ----
    def save_map(self, name):
        problem = self.gate.save_allowed()
        if problem is None and self.save_proc is not None:
            problem = 'SAVE_IN_PROGRESS'
        if problem is None and (not self.save_dir or not name.replace('_', '').replace('-', '').isalnum()):
            problem = 'BAD_SAVE_TARGET'
        if problem is None and (Path(self.save_dir) / (name + '.yaml')).exists():
            problem = 'SAVE_TARGET_EXISTS'                        # 기존 지도는 덮어쓰지 않는다
        if problem:
            self.run([('event', {'type': 'save_rejected', 'code': problem})])
            return
        Path(self.save_dir).mkdir(parents=True, exist_ok=True)
        base = str(Path(self.save_dir) / name)
        # 기존 nav2_map_server 저장 도구를 재사용한다. SAVE 성공·등록·재로드·위치 확정은 서로 다른 상태다.
        # --free 0.196: 기존 map_save_worker와 같은 값. 기본값 0.25로 저장하면 미탐색 회색(205, 점유 확률 0.196)이 다시 불러올 때
        # '자유 공간'이 되어, 저장 지도 모드에서 미지 목표·미지 통과 금지가 무력해진다(s10~s42에서 로드한 지도의 미지 셀 0개로 확인).
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base, '--fmt', 'pgm', '--free', '0.196', '--ros-args',
               '-p', 'save_map_timeout:=5.0', '-p', f'use_sim_time:={str(self.get_parameter("use_sim_time").value).lower()}']
        self.save_proc = (subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL), base,
                          time.monotonic(), self.map_hash)
        self.run([('event', {'type': 'save_started', 'path': base})])

    def poll_save(self):
        if self.save_proc is None:
            return
        proc, base, started, content = self.save_proc
        rc = proc.poll()
        if rc is None:
            if time.monotonic() - started > 15:
                proc.kill()
            return
        self.save_proc = None
        files = [Path(base + '.yaml'), Path(base + '.pgm')]
        ok = rc == 0 and all(f.is_file() and f.stat().st_size > 0 for f in files)
        self.last_save = {'ok': ok, 'path': base, 'grid_hash': content,
                          'files': {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files if f.is_file()}}
        self.run([('event', {'type': 'save_result', **self.last_save})])

    # ---- Nav2·Frontier ----
    def on_nav_status(self, m):
        active = [bytes(g.goal_info.goal_id.uuid).hex() for g in m.status_list if g.status in (1, 2, 3)]
        foreign = [u for u in active if u not in self.own_ids]
        self.gate.s = self.state()
        self.run(self.gate.on_foreign(foreign, time.monotonic()))

    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = yaw_quat(float(yaw))
        return p

    def plan(self, token, x, y, yaw):
        if not self.planner.server_is_ready():
            self.run(self.gate.on_path(token, False, [], time.monotonic()))
            return
        goal = ComputePathToPose.Goal()
        goal.goal, goal.planner_id, goal.use_start = self.pose(x, y, yaw), 'GridBased', False

        def accepted(f):
            h = f.result()
            if h is None or not h.accepted:
                self.run(self.gate.on_path(token, False, [], time.monotonic()))
                return
            h.get_result_async().add_done_callback(done)

        def done(f):
            r = f.result()
            pts = [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses] if r else []
            self.gate.s = self.state()
            self.run(self.gate.on_path(token, bool(r) and r.status == 4 and bool(pts), pts, time.monotonic()))
        self.planner.send_goal_async(goal).add_done_callback(accepted)

    def send_nav(self, token, x, y, yaw):
        if not self.nav.server_is_ready():
            self.run(self.gate.on_nav_response(token, False, time.monotonic()))
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(x, y, yaw)
        uid = uuid.uuid4().bytes
        self.own_ids.add(uid.hex())
        self.own_recent = (self.own_recent + [uid.hex()])[-20:]
        self.publish_status()               # Nav2가 목표를 알리기 전에 선언이 먼저 나가게 한다

        def accepted(f):
            h = f.result()
            if h is None or not h.accepted:
                self.run(self.gate.on_nav_response(token, False, time.monotonic()))
                return
            self.nav_handles[token] = h
            h.get_result_async().add_done_callback(done)
            if token in self.cancel_wanted:
                h.cancel_goal_async()

        def done(f):
            r = f.result()
            self.nav_handles.pop(token, None)
            self.cancel_wanted.discard(token)
            if r is not None:
                self.run(self.gate.on_nav_result(token, NAV_STATUS.get(r.status, 'ABORTED'), time.monotonic()))
        self.nav.send_goal_async(goal, goal_uuid=UUID(uuid=list(uid))).add_done_callback(accepted)

    async def execute_frontier(self, handle):
        rid = 'frontier-' + bytes(handle.goal_id.uuid).hex()[:16]
        pose = handle.request.pose
        req = Request(rid, 'frontier', pose.pose.position.x, pose.pose.position.y, quat_yaw(pose.pose.orientation),
                      pose.header.frame_id or 'map', ttl_s=10.0)
        # explore_lite(Humble)는 ABORTED를 받으면 그 Frontier를 영구 제외한다. 맵핑이 실행 중이 아닐 때(시작 전·일시정지·해제)의
        # 목표는 판정 문제가 아니므로 abort하지 않고, 탐색을 멈추게 한 뒤 클라이언트가 취소할 때까지 기다린다(이동 권한은 주지 않음).
        outcome = None
        if self.gate.mapping == 'RUNNING':
            fut = Future()
            self.frontier_waiters[rid] = fut
            self.gate.s = self.state()
            self.run(self.gate.request(req, time.monotonic()))
            outcome = await fut
        if outcome != 'SUCCEEDED' and self.gate.mapping != 'RUNNING' and not handle.is_cancel_requested:
            self.explore_pub.publish(Bool(data=False))
            waiter = Future()
            self.cancel_waiters.append((handle, waiter, time.monotonic() + 3.0))
            await waiter
        result = NavigateToPose.Result()
        if handle.is_cancel_requested:
            handle.canceled()
        elif outcome == 'SUCCEEDED':
            handle.succeed()
        else:
            handle.abort()          # 거부도 ABORTED로 돌려야 explore_lite가 그 Frontier를 제외한다
        return result

    def cancel_frontier(self, handle):
        rid = 'frontier-' + bytes(handle.goal_id.uuid).hex()[:16]
        self.replay.append(('cancel', rid))
        return CancelResponse.ACCEPT

    # ---- 동작 실행 ----
    def transition_meta(self):
        """[V3e] 사건에 붙이는 결속 정보: 지금 게이트가 보는 Central·Edge 세대와 arm. 값을 지어내지 않는다(없으면 None)."""
        c, e = self.gate.s.get('central') or {}, self.gate.s.get('edge') or {}
        es = c.get('edge_session') or [None, None]
        return {'central_session': c.get('session'), 'edge_boot': c.get('edge_boot'), 'edge_session': es[0], 'edge_epoch': es[1],
                'fault_epoch': e.get('fault_epoch'), 'arm_id': self.gate.arm.arm_id if self.gate.arm else None,
                'armed': self.gate.arm is not None}

    def emit(self, pub, d):
        if pub is self.event_pub:
            # [V3e] 전이 사건: 일련번호(이 프로세스 안에서 단조), 게이트 단조·벽 시각(같은 순간에 한 번만 읽음), 결속 정보.
            self.event_seq += 1
            mono, wall = time.monotonic(), time.time()
            d = {**d, 'gate_seq': self.event_seq, 'gate_t_mono': round(mono, 6), 'gate_t_wall': round(wall, 6),
                 'gate_boot': self.boot, 'binding': self.transition_meta()}
        d = {'t_mono': round(time.monotonic(), 3), **d}
        data = json.dumps(d, ensure_ascii=False)
        pub.publish(String(data=data))
        if self.log_path:
            with open(self.log_path, 'a') as f:
                f.write(data + '\n')

    def run(self, actions):
        for a in actions:
            kind = a[0]
            if kind == 'result':
                _, rid, outcome, code = a
                self.emit(self.result_pub, {'request_id': rid, 'outcome': outcome, 'code': code})
                if outcome in TERMINAL and rid in self.frontier_waiters:
                    self.frontier_waiters.pop(rid).set_result(outcome)
                    if self.executor is not None:
                        self.executor.wake()
            elif kind == 'plan':
                self.plan(*a[1:])
            elif kind == 'send_nav':
                self.send_nav(*a[1:])
            elif kind == 'cancel_nav':
                h = self.nav_handles.get(a[1])
                if h is None:
                    self.cancel_wanted.add(a[1])
                else:
                    h.cancel_goal_async()
            elif kind == 'cancel_foreign':
                if self.cancel_all_cli.service_is_ready():
                    self.cancel_all_cli.call_async(CancelGoal.Request())     # 0 UUID·0 stamp = 모두 취소
            elif kind == 'edge_open':
                self.edge_op_pub.publish(String(data=json.dumps({'op': 'open', 'request': a[1]})))
            elif kind == 'edge_withdraw':                  # 만료·세대 변경·해제된 대기 요청이 연 준비 상태의 회수 요청
                self.edge_op_pub.publish(String(data=json.dumps({'op': 'withdraw', 'request': a[1]})))
            elif kind == 'explore':
                self.explore_pub.publish(Bool(data=bool(a[1])))
            elif kind == 'event':
                self.emit(self.event_pub, a[1])
            elif kind == 'replay_frontier':
                self.replay.append(('request', a[1]))

    def tick(self):
        now = time.monotonic()
        self.run(self.gate.update(self.state(), now))
        pending, self.replay = self.replay, []
        for kind, arg in pending:
            if kind == 'cancel':
                self.run(self.gate.cancel(arg, 'USER_CANCEL_FRONTIER', now))
            else:
                self.run(self.gate.request(arg, now))
        auth = self.gate.authority()
        key = (auth.get('authorize') is True, auth.get('authorization_id'))
        if key != self.last_authority:
            # [V3e] 승인 전이 사건을 **발행보다 먼저** 남긴다: 기록 시각 ≤ binder가 새 승인 값을 받는 시각.
            self.last_authority = key
            self.emit(self.event_pub, {'type': 'authority', 'authorize': key[0], 'authorization_id': key[1],
                                       'request_id': auth.get('request_id')})
        self.auth_pub.publish(String(data=json.dumps(auth)))
        for item in list(self.cancel_waiters):
            handle, waiter, deadline = item
            if handle.is_cancel_requested or now > deadline:
                self.cancel_waiters.remove(item)
                waiter.set_result(True)
                if self.executor is not None:
                    self.executor.wake()
        # explore_lite는 실행 즉시 탐색을 시작한다. START 전에는 한 번 멈춰 둔다.
        if not self.explore_initialized and self.explore_pub.get_subscription_count() > 0 and self.gate.mapping == 'IDLE':
            self.explore_initialized = True
            self.explore_pub.publish(Bool(data=False))
        self.poll_save()

    def publish_status(self):
        snap = self.gate.snapshot()
        snap.update(t_mono=round(time.monotonic(), 3), last_save=self.last_save,
                    motion=self.gate.s.get('motion'), owned_nav_goals=list(self.own_recent))
        self.status_pub.publish(String(data=json.dumps(snap, ensure_ascii=False)))



def _shutdown_race(exc):
    """[V3b 2026-11-30] 종료 신호가 컨텍스트를 먼저 닫은 뒤 spin·타이머가 내는 RCLError만 정상 종료로 본다(컨텍스트가 살아 있으면 결함)."""
    return isinstance(exc, RCLError) and not rclpy.ok()

def main():
    # [V3f 2026-11-30] 정렬된 종료: 종료 신호는 표시만 하고, 실행 루프를 빠져나온 뒤 **컨텍스트가 살아 있을 때** 노드(DDS 개체)를 먼저 해제하고
    # 그다음 컨텍스트를 닫는다. 기본 rclpy 신호 처리기는 신호 즉시 컨텍스트를 닫아, 해제가 닫힌 컨텍스트 위에서 일어났다
    # (k12a-normal: 정리 단계 SIGSEGV in rmw_fastrtps_shared_cpp, 약 1/10). 원인은 확정하지 못했다 — 효과는 반복 실행으로만 판단한다.
    stop = {'signal': None}

    def on_signal(signum, _frame):
        stop['signal'] = signum
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    node = GateNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and stop['signal'] is None:
            executor.spin_once(timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError as exc:                   # [V3b] 컨텍스트가 닫힌 뒤의 대기 집합 오류(k8a-fdaudit)만 정상 종료
        if not _shutdown_race(exc):
            raise
    finally:
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown(timeout_sec=1.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
