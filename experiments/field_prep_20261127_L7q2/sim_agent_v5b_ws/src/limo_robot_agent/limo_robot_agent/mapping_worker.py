"""Motor-locked web mapping sessions: SLAM Toolbox + Frontier candidates + mapping-owned Nav2 goals.

Ported selectively from origin/main `mapping_worker.py` (ea2d963) onto the local RosRobot:
- the worker owns exactly the processes it spawned (`spawn_owned`, PDEATHSIG) and never stops others;
- START refuses an occupied graph (existing SLAM / explore / candidates node or `/map` publisher);
- each Frontier goal is reserved with Fleet before submission; PAUSE/STOP cancel only the owned goal and wait
  for its NavigateToPose terminal plus the FollowPath sub-action terminal;
- the local journal fences commands; a lost connection or lease (renew fence) makes the session UNKNOWN,
  halts the owned goal, stops owned processes and never restarts by itself;
- SAVE writes raster (`map_saver_cli --free 0.196`, keeps unknown 205 pixels) and posegraph independently,
  then, when the operator selected a registered floor, uploads the bundle for Map Registry registration.

Real-robot use is refused by agent_node (SIM/isolated only) until field safety conditions are cleared.
"""
import base64
import hashlib
import json
import math
import re
import subprocess
import threading
import time
import uuid
from pathlib import Path

from geometry_msgs.msg import PoseArray
from std_msgs.msg import String

from .local_process import spawn_owned, stop_owned, write_json
from . import frontier_policy as fp

MEMORY_MAX_AGE_S = 1.5
GATE_PENDING_GRACE_S = 0.8  # 세션 유지 중 STALL_PENDING 허용 상한[s] = Watchdog 0.5 s + 감시 주기 여유. 주행 차단의 기준은 Watchdog — v3 후보
GRANT_GRACE_S = 1.0      # Watchdog 허가 확인 대기(정상 약 0.2 s) 유예 상한[s] — 2026-11-27 수정 후보
MEMORY_READY_HOLD_S = 8.0
# 2026-11-27 v4 후보: 유지 감시에서 이 사유들은 세션을 버리지 않고 '안전 보류'(주행 중지·SLAM 유지)로 처리한다.
# 목록 밖의 사유(서버·Lease 상실, 모터 경로·입력 배타성 이상, 알 수 없는 값)는 배포본처럼 UNKNOWN 이다.
HOLD_REASONS = ('WATCHDOG_NOT_AUTHORIZED', 'WATCHDOG_MODE_NOT_MAPPING', 'OPERATING_MODE_NOT_MAPPING', 'GATE_NOT_NORMAL', 'LIDAR_STALE', 'ODOM_STALE', 'OBSTACLE_MEMORY_')

GOAL_DONE = ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED')


def executable(package, name):
    from ament_index_python.packages import get_package_prefix
    path = Path(get_package_prefix(package)) / 'lib' / package / name
    if not path.is_file():
        raise FileNotFoundError(path)
    return path


class MappingWorker:
    def __init__(self, robot, agent, state_dir, slam_params=None, real_mode=False, allow_motor=False, *,
                 scan_topic='', require_memory=False):
        from slam_toolbox.srv import SerializePoseGraph

        self.robot, self.agent = robot, agent
        self.real_mode = bool(real_mode)
        self.allow_motor = bool(allow_motor)
        self.scan_topic = scan_topic
        self.require_memory = bool(require_memory and self.real_mode)
        self.memory_sample = None
        if self.require_memory:
            self.memory_sub = robot.create_subscription(
                String, '/collision_monitor/memory_status', self.on_memory_status, 10
            )
        self.root = Path(state_dir).resolve() / 'mapping_worker'
        self.root.mkdir(parents=True, exist_ok=True)
        self.path = self.root / 'journal.json'
        self.state = {}
        self.status = 'IDLE'
        self.detail = ''
        if self.path.exists():
            try:
                self.state = json.loads(self.path.read_text())
                if self.state.get('session_id') or self.state.get('pending'):
                    self.status = 'UNKNOWN'          # never resume or adopt an unfinished session after restart
                    self.detail = 'previous session unresolved at agent start'
            except (OSError, ValueError):
                self.status = 'UNKNOWN'
                self.detail = 'journal unreadable'
        self.processes = []
        self.hold = None                       # 안전 보류 사유(v4 후보). None 이면 보류 아님
        self.candidates = None
        self.goal = None
        self.attempted = set()
        self.recorded = set()
        self.outcomes = []               # 2026-11-21: per-goal results (x, y, status, t, kind) for frontier_policy
        self.last_decision = None        # why the last offer() did / did not send a goal (operator-visible)
        self.decisions = []              # last 20 decisions (frontier / reposition / stop with skip reasons)
        self.repositions = 0
        self.fence = 0.
        self.plan = {}
        self.started_mono = None
        self.stop_reason = None          # why Frontier goals are no longer offered (limits), never a completion claim
        self.geofence_rejected = 0
        self.finished = threading.Event()
        self.sub = robot.create_subscription(PoseArray, '/fleet/frontier_candidates', self.on_candidates, 10)
        self.serializer = robot.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.serialize_request = SerializePoseGraph.Request
        self.tools_error = None
        try:
            self.slam = executable('slam_toolbox', 'async_slam_toolbox_node')
            self.frontier = executable('explore_lite', 'fleet_frontier_candidates')
            self.map_saver = executable('nav2_map_server', 'map_saver_cli')
        except Exception as exc:   # reported as START failure, never a silent fallback to `explore`
            self.tools_error = f'{type(exc).__name__}: {exc}'
        self.slam_params = slam_params
        if not self.slam_params:
            try:
                from ament_index_python.packages import get_package_share_directory
                self.slam_params = str(Path(get_package_share_directory('limo_capstone')) / 'config/integrated_slam_params.yaml')
            except Exception:
                self.slam_params = None
        robot.frontier_allowed = self.frontier_allowed
        robot.fleet_goal_allowed = lambda: self.status == 'IDLE'
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------ status
    def snapshot(self):
        return {'enabled': True, 'status': self.status, 'session_id': self.state.get('session_id'), 'detail': self.detail,
                'processes_started': bool(self.processes), 'goal': dict(self.goal) if self.goal else None,
                'hold': getattr(self, 'hold', None), 'slam_kept': self.status == 'UNKNOWN' and bool(self.processes) and self.processes[0].poll() is None,
                'frontier_candidates': len(self.candidates[1].poses) if self.candidates else None,
                'attempted_goals': len(self.attempted), 'tools_error': self.tools_error,
                'goal_outcomes': {k: sum(1 for o in self.outcomes if o['status'] == k) for k in ('SUCCEEDED',) + fp.DONE_FAIL},
                'repositions': self.repositions, 'last_decision': self.last_decision, 'recent_decisions': list(self.decisions[-20:]),
                'mode': self.plan.get('mode'), 'parent_map_version_id': self.plan.get('parent_map_version_id'),
                'geofence': bool(self.plan.get('geofence')), 'geofence_rejected': self.geofence_rejected,
                'limits': self.plan.get('limits'), 'stop_reason': self.stop_reason,
                'elapsed_s': round(time.monotonic() - self.started_mono, 1) if self.started_mono else None}

    def request(self, action, timeout=2.0, **fields):
        return self.agent.http.post('/agent/operation', dict(robot_id=self.agent.robot_id, agent_boot_id=self.agent.boot_id,
                                                             kind='mapping', action=action, **fields), timeout=timeout)

    def watchdog_ready(self):
        return not getattr(self.robot, 'require_motion_watchdog', False) or self.robot.watchdog_ok()

    def locked(self):
        """Watchdog(필요한 경우) 허가와 모터 경로가 모두 정상인지. 목표 전송 검사에 쓴다."""
        return self.watchdog_ready() and self.motor_path_safe()

    def motor_path_safe(self):
        """Motor path acceptable for mapping goals.

        LOCKED: no /cmd_vel publisher or subscriber (real robot / isolated graph, Gate output is /cmd_vel_locked).
        SIM_GATED: the existing simulation-only policy (`motor_policy.motor_path_allowed`): mode sim, simulated,
        allow_sim_safety_gate, use_sim_time and the stall gate as the ONLY /cmd_vel publisher; additionally at most one
        consumer (the simulator bridge). The Safety Gate is never bypassed or replaced."""
        status, info = self.robot._motor_path_status()
        if status == 'LOCKED':   # no /cmd_vel publisher AND the Gate is alive publishing /cmd_vel_locked
            return self.robot.count_subscribers('/cmd_vel') == 0
        if self.real_mode and self.allow_motor:
            pubs = info.get('cmd_vel_publishers') or []
            foreign = info.get('foreign_writers') or []
            return status == 'ARMED' and not foreign and pubs == ['stall_detector_node']
        if self.real_mode:
            return False
        return status == 'SIM_GATED' and self.robot.count_subscribers('/cmd_vel') <= 1

    def _grant_pending(self, mp):
        """Watchdog 가 *새 허가의 두 번째 확인 메시지*를 기다리는 짧은 구간인지 판단한다(2026-11-27 수정 후보).

        배경: ModePolicy.accept 는 새 허가(예: frontier 목표가 생겨 goal_ok 가 True 가 되는 순간)를 받으면 안전을 위해
        기존 허가를 먼저 없애고(mode=None, last_reject=GRANT_AWAITING_SECOND_MESSAGE) 0.15 s 이상 뒤의 두 번째 메시지로 확정한다.
        기존 코드는 이 구간을 '모드 이탈'로 보고 맵핑 세션을 UNKNOWN 으로 끝내 실차(real) 맵핑이 첫 목표에서 항상 실패했다.

        안전 근거: 이 구간 동안 Watchdog 은 cur=None 이라 nav 명령을 *계속 차단*한다(permits → NO_MODE_POLICY). 따라서 Agent 가
        세션을 유지해도 주행 허가 범위는 넓어지지 않는다. 대기 사유일 때만, 그리고 GRANT_GRACE_S 이내에서만 유예하며,
        잘못된 메시지·발행자 불일치(_narrow)·시간 초과는 기존처럼 즉시 이탈로 처리한다. 다른 admission 조건은 그대로 검사한다."""
        if mp.get('mode') is not None or mp.get('last_reject') != 'GRANT_AWAITING_SECOND_MESSAGE':
            return False
        now = time.monotonic()
        since = getattr(self, 'grant_pending_since', None)
        if since is None:
            since = self.grant_pending_since = now
        return now - since <= GRANT_GRACE_S

    def real_admission_error(self, maintaining=False):
        """Fail-closed real-robot admission check: never relies on a single flag or Gate NORMAL alone.

        maintaining=True 는 *이미 MAPPING 중인 세션의 유지 감시*에서만 쓴다. 두 가지 짧은 대기(Watchdog 허가 확인, Gate
        STALL_PENDING)만 유예한다. START·RESUME·Frontier 목표 전송 검사(maintaining=False)는 배포본처럼 엄격하다."""
        if not self.agent.is_execution_allowed():
            return 'SERVER_DISCONNECTED_OR_STALE'
        sess = self.agent.session_snapshot()
        lease = sess.get('lease') if isinstance(sess, dict) else None
        if not isinstance(lease, dict) or not lease.get('owner') or not isinstance(lease.get('epoch'), int):
            return 'LEASE_MISSING'
        if not isinstance(lease.get('expires_at'), (int, float)) or float(lease['expires_at']) <= time.time():
            return 'LEASE_EXPIRED'
        om = (sess.get('operating_mode') or {}).get('mode') if isinstance(sess, dict) else None
        if om != 'MAPPING':
            return f'OPERATING_MODE_NOT_MAPPING:{om}'
        if not self.robot.watchdog_ok():
            return 'WATCHDOG_NOT_AUTHORIZED'
        wd = getattr(self.robot, 'motion_watchdog', None)
        mp = (wd[1].get('mode_policy') if wd and isinstance(wd[1], dict) else None) or {}
        if mp.get('enabled') is not True or (mp.get('mode') != 'MAPPING' and not (maintaining and self._grant_pending(mp))):
            return 'WATCHDOG_MODE_NOT_MAPPING'
        if mp.get('mode') == 'MAPPING':
            self.grant_pending_since = None
        if mp.get('nav_input_ok') is not True or mp.get('manual_input_ok') is not True:
            return 'WATCHDOG_INPUT_NOT_EXCLUSIVE'
        conflict_age = mp.get('source_conflict_age_s')
        if isinstance(conflict_age, (int, float)) and conflict_age < 3.0:
            return 'MOTION_SOURCE_CONFLICT'
        if not self.motor_path_safe():          # Watchdog 허가는 위에서 따로 검사한다(사유를 섞지 않는다)
            return 'MOTOR_PATH_UNSAFE'
        gate = self.robot._gate_evaluation()
        if (gate.get('rx_fresh') is not True or gate.get('source_fresh') is not True
                or not (self._gate_status_ok(gate) if maintaining else gate.get('status') == 'NORMAL') or gate.get('fault_latched') is not False
                or gate.get('cmd_blocked') is not False):
            return f"GATE_NOT_NORMAL:{gate.get('status', 'UNKNOWN')}"
        scan_age = self.robot._age('scan')
        odom_age = self.robot._age('odom')
        if scan_age is None or scan_age >= 1.0:
            return 'LIDAR_STALE'
        if odom_age is None or odom_age >= 1.0:
            return 'ODOM_STALE'
        if getattr(self, 'require_memory', False):
            return self.memory_problem()
        return None

    def _gate_status_ok(self, gate):
        """Gate 상태가 맵핑 유지에 허용되는지: NORMAL, 또는 래치 전 STALL_PENDING 이 GATE_PENDING_GRACE_S 이내
        (2026-11-27 수정 후보 — Watchdog 의 _tolerate_stall_pending 과 같은 근거). fault_latched·cmd_blocked 검사는 호출부에 남는다."""
        status = gate.get('status')
        if status != 'STALL_PENDING':
            self.gate_pending_since = None
            return status == 'NORMAL'
        now = time.monotonic()
        # 감시 루프가 한동안 평가하지 않은 뒤의 PENDING 은 새 구간이다(이전 구간의 시작 시각을 이어 쓰지 않음)
        if getattr(self, 'gate_pending_since', None) is None or now - getattr(self, 'gate_pending_last', now) > 0.5:
            self.gate_pending_since = now
        self.gate_pending_last = now
        return now - self.gate_pending_since <= GATE_PENDING_GRACE_S

    def memory_source_fresh(self, stamp):
        now = self.robot.get_clock().now().nanoseconds * 1e-9
        return -0.05 <= now - stamp <= MEMORY_MAX_AGE_S

    def on_memory_status(self, msg):
        try:
            status = json.loads(msg.data)
            stamp = float(status['stamp'])
            ok = status['state'] == 'OK' and math.isfinite(stamp) and self.memory_source_fresh(stamp)
        except (ValueError, KeyError, TypeError, OverflowError):
            ok = False
        if not ok:
            self.memory_sample = None
            return
        now = time.monotonic()
        prior = self.memory_sample
        if prior is not None and stamp <= prior[0]:
            self.memory_sample = None
            return
        ready_since = prior[2] if prior and now - prior[1] <= MEMORY_MAX_AGE_S else now
        self.memory_sample = (stamp, now, ready_since)

    def memory_problem(self):
        sample = self.memory_sample
        now = time.monotonic()
        if not sample or now - sample[1] > MEMORY_MAX_AGE_S or not self.memory_source_fresh(sample[0]):
            return 'OBSTACLE_MEMORY_NOT_HEALTHY'
        if now - sample[2] < MEMORY_READY_HOLD_S:
            return 'OBSTACLE_MEMORY_WARMING_UP'
        return None

    def frontier_allowed(self, session_id):
        if not (self.status == 'MAPPING' and getattr(self, 'hold', None) is None and self.state.get('session_id') == session_id
                and time.monotonic() < self.fence and self.locked()):
            return False
        if self.real_mode and self.real_admission_error() is not None:
            return False
        return True

    def on_candidates(self, message):
        if message.header.frame_id == 'map':
            self.candidates = time.monotonic(), message

    @staticmethod
    def single_node(endpoints, name):
        return len(endpoints) == 1 and endpoints[0].node_name == name and endpoints[0].node_namespace == '/'

    def ready(self):
        return (len(self.processes) == 2 and all(p.poll() is None for p in self.processes)
                and self.locked() and self.robot.nav.server_is_ready()
                and (self.robot._age('map') or float('inf')) < 3
                and self.single_node(self.robot.get_publishers_info_by_topic('/map'), 'slam_toolbox')
                and self.single_node(self.robot.get_publishers_info_by_topic('/fleet/frontier_candidates'), 'fleet_frontier_candidates')
                and self.candidates is not None and time.monotonic() - self.candidates[0] < 4)

    def nav_idle(self):
        nav = self.robot._nav2_goals()
        return (nav['publishers'] == 1 and nav['active_count'] == 0 and not nav.get('foreign_active_goal_uuids')
                and self.robot.active is None)

    # ------------------------------------------------------------ processes
    def launch(self, session):
        if self.tools_error:
            raise RuntimeError('mapping tools unavailable: ' + self.tools_error)
        if (not self.locked() or self.robot.count_publishers('/map') or self.robot.count_publishers('/fleet/frontier_candidates')
                or self.serializer.service_is_ready()
                or any(name in ('explore_node', 'explore', 'explore_lite', 'fleet_frontier_candidates', 'slam_toolbox')
                       for name, _ in self.robot.get_node_names_and_namespaces())):
            raise RuntimeError('mapping graph is occupied or motor path is unlocked')
        self.candidates = None
        sim = str(self.robot._use_sim_time()).lower()
        slam_cmd = [self.slam, '--ros-args', '-p', 'use_sim_time:=' + sim]
        if self.slam_params:
            slam_cmd[2:2] = ['--params-file', self.slam_params]
        if self.scan_topic:
            slam_cmd.extend(['-p', 'scan_topic:=' + self.scan_topic])
        specs = (
            ('slam', slam_cmd),
            ('frontier', [self.frontier, '--ros-args', '-p', 'use_sim_time:=' + sim, '-p', 'costmap_topic:=/map',
                          '-p', 'costmap_updates_topic:=/map_updates', '-p', 'robot_base_frame:=base_footprint']),
        )
        for name, cmd in specs:
            with (session / (name + '.log')).open('x') as log:
                self.processes.append(spawn_owned(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=log))
        write_json(session / 'processes.json', [{'pid': p.pid, 'cmd': [str(x) for x in c]} for p, (_, c) in zip(self.processes, specs)])

    def wait(self, fn, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if fn():
                return True
            time.sleep(.1)
        return False

    def stop_processes(self):
        while self.processes:
            stop_owned(self.processes[-1])
            self.processes.pop()

    # ------------------------------------------------------------ Frontier goals
    @staticmethod
    def inside(poly, x, y):
        inside = False
        for i in range(len(poly)):
            (xi, yi), (xj, yj) = poly[i], poly[i - 1]
            if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                inside = not inside
        return inside

    def limit_reached(self):
        lim = self.plan.get('limits') or {}
        if self.started_mono and time.monotonic() - self.started_mono > lim.get('max_duration_s', 900):
            return 'MAX_DURATION'
        if len(self.attempted) >= lim.get('max_goals', 40):
            return 'MAX_GOALS'
        v = (getattr(self.robot, 'limo', None) or {}).get('voltage')
        if lim.get('min_battery_v') and (v is None or v < lim['min_battery_v']):
            return 'LOW_BATTERY' if v is not None else 'BATTERY_UNKNOWN'
        return None

    def offer(self):
        if not self.nav_idle():
            return
        if self.stop_reason is None:
            self.stop_reason = self.limit_reached()
        if self.stop_reason:
            return       # operator decides PAUSE / SAVE / STOP; the worker only stops offering goals
        if self.goal and self.goal['status'] not in GOAL_DONE:
            return
        if not self.candidates or not self.ready():
            return
        now = time.monotonic()
        if self.goal and self.goal['status'] in GOAL_DONE and self.goal['command_id'] not in self.recorded:
            self.recorded.add(self.goal['command_id'])
            self.outcomes.append({'x': self.goal['x'], 'y': self.goal['y'], 'status': self.goal['status'], 't': now, 'kind': self.goal.get('kind', 'frontier')})
        if fp.consecutive_failures(self.outcomes) >= fp.MAX_CONSECUTIVE_FAILS:
            self.stop_reason = 'GOALS_FAILING'        # probably blocked (Nav2 / Gate stall); not an exploration result
            self.last_decision = {'decision': 'STOP', 'reason': 'GOALS_FAILING', 'last': self.outcomes[-1]}
            self.decisions.append(self.last_decision); return
        robot_xy = self.robot_xy()
        fence = self.plan.get('geofence')
        cands = []
        for pose in self.candidates[1].poses:
            xy = (round(pose.position.x, 2), round(pose.position.y, 2))
            if fence and all(math.isfinite(v) for v in xy) and not self.inside(fence, *xy):
                self.geofence_rejected += 1
                continue
            cands.append(xy)
        xy, skipped = fp.pick_candidate(cands, robot_xy, self.outcomes, now)
        kind = 'frontier'
        if xy is None:
            grid, meta = self.grid()
            xy, score = (fp.pick_reposition(grid, meta, robot_xy, self.outcomes, now) if self.repositions < fp.MAX_REPOSITIONS else (None, 0))
            if xy is None:
                self.stop_reason = 'EXHAUSTED'        # no usable candidate and no informative reachable cell: stop offering
                self.last_decision = {'decision': 'STOP', 'reason': 'EXHAUSTED', 'candidates': len(cands), 'skipped': skipped,
                                      'repositions': self.repositions, 'robot': robot_xy}
                self.decisions.append(self.last_decision); return
            kind = 'reposition'; self.repositions += 1
        self.last_decision = {'decision': kind.upper(), 'goal': xy, 'candidates': len(cands), 'skipped': skipped,
                              'robot': None if robot_xy is None else (round(robot_xy[0], 2), round(robot_xy[1], 2))}
        self.decisions.append(self.last_decision); self.decisions = self.decisions[-20:]
        if True:                                 # (kept as a block: the previous for-loop body, now one decision per offer)
            self.attempted.add(xy)
            cid, sid = uuid.uuid4().hex, self.state['session_id']
            goal = {'command_id': cid, 'status': 'SUBMITTING', 'goal_uuid': None, 'x': xy[0], 'y': xy[1], 'kind': kind}
            previous = self.goal
            if previous:
                write_json(self.root / sid / ('goal-' + previous['command_id'] + '.json'), previous.copy())
            if self.request('reserve_goal', session_id=sid, goal_id=cid, previous=previous).get('reserved') is not True:
                return
            self.goal = goal
            write_json(self.root / sid / ('goal-' + cid + '.json'), goal)

            def ack(status, detail, progress=None):
                if status != 'EXECUTING':
                    goal.update(status=status, detail=detail, **(progress or {}))

            self.robot.start_frontier(dict(mission_id=sid, command_id=cid, expires_at=time.time() + 3,
                                           payload={'goal': {'frame_id': 'map', 'x': xy[0], 'y': xy[1]}}), ack)
            return

    def robot_xy(self):
        """Robot position in the SLAM map frame (TF map->base_footprint), None if unavailable."""
        try:
            import rclpy
            tr = self.robot.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return (tr.transform.translation.x, tr.transform.translation.y)
        except Exception:
            return None

    def grid(self):
        lock = getattr(self.robot, 'lock', None)
        try:
            if lock is not None:
                with lock: return getattr(self.robot, 'map_a', None), dict(getattr(self.robot, 'map_meta', None) or {})
            return getattr(self.robot, 'map_a', None), dict(getattr(self.robot, 'map_meta', None) or {})
        except Exception:
            return None, {}

    def halt_goal(self):
        goal = self.goal
        if goal is None:
            return self.nav_idle()
        if goal['status'] not in GOAL_DONE:
            self.robot.cancel_frontier(dict(mission_id=self.state['session_id'], command_id=uuid.uuid4().hex), lambda *a: None)
        # Terminal = our UUID ended (or was never accepted) and, for an accepted goal, the controller FollowPath ended too.
        return self.wait(lambda: self.nav_idle() and (
            goal['status'] == 'REJECTED' and self.robot.active is None
            or goal['status'] in ('SUCCEEDED', 'FAILED', 'CANCELED') and goal.get('goal_uuid') and self.follow_path_terminal()), 6)

    def follow_path_terminal(self):
        """FollowPath seen active then terminal, OR no FollowPath goal running now (unique controller_server, stable GID,
        no non-terminal status). The second form covers a goal canceled while still planning or in a recovery behaviour,
        when the controller never started; previously that left PAUSE/STOP without evidence (UNKNOWN)."""
        if self.robot.follow_path_idle():
            return True
        ev = self.robot.manual_idle_evidence() if hasattr(self.robot, 'manual_idle_evidence') else {}
        return bool((ev.get('follow_path') or {}).get('ok'))

    # ------------------------------------------------------------ SAVE
    def save_map(self, directory):
        directory.mkdir()
        prefix = directory / 'map'
        evidence = dict(yaml_ok=False, pgm_ok=False, posegraph_ok=False)
        try:
            with (directory / 'raster.log').open('x') as log:
                # Nav2 writes unknown as 205/255 (p=0.19608). free 0.196 keeps those pixels UNKNOWN on reload.
                child = spawn_owned([self.map_saver, '-f', prefix, '--fmt', 'pgm', '--free', '0.196', '--ros-args',
                                     '-p', 'map_subscribe_transient_local:=true'], stdout=log, stderr=log)
                try:
                    saved = child.wait(timeout=7) == 0
                except subprocess.TimeoutExpired:
                    stop_owned(child, grace=1)
                    saved = False
            for ext in ('yaml', 'pgm'):
                f = prefix.with_suffix('.' + ext)
                evidence[ext + '_ok'] = saved and f.is_file() and f.stat().st_size > 0
        except OSError:
            pass  # raster failure leaves its evidence false; the graph is still attempted
        try:
            if self.serializer.service_is_ready():
                req = self.serialize_request()
                req.filename = str(directory / 'graph')
                future = self.serializer.call_async(req)
                if not self.wait(future.done, 6):
                    future.cancel()
                    return 'UNKNOWN', evidence
                response = future.result()
                evidence['posegraph_ok'] = response.result == 0 and all(
                    (directory / ('graph.' + e)).is_file() and (directory / ('graph.' + e)).stat().st_size for e in ('posegraph', 'data'))
        except Exception:
            return 'UNKNOWN', evidence     # partial posegraph files are kept for inspection
        return ('OK' if all(evidence.values()) else 'FAILED'), evidence

    def upload_saved(self, directory, ref):
        files = {'yaml': directory / 'map.yaml', 'pgm': directory / 'map.pgm',
                 'posegraph': directory / 'graph.posegraph', 'data': directory / 'graph.data'}
        payload = dict(robot_id=self.agent.robot_id, agent_boot_id=self.agent.boot_id, **ref,
                       yaml_b64=base64.b64encode(files['yaml'].read_bytes()).decode('ascii'),
                       pgm_b64=base64.b64encode(files['pgm'].read_bytes()).decode('ascii'),
                       posegraph_b64=base64.b64encode(files['posegraph'].read_bytes()).decode('ascii'),
                       posegraph_data_b64=base64.b64encode(files['data'].read_bytes()).decode('ascii'),
                       evidence={'sensors': {'slam_raster': {'lidar': True, 'depth': False, 'memory': False,
                                                             'basis': 'worker-owned async_slam_toolbox_node'}},
                                 'field_verification': 'UNVERIFIED', 'robot_mode': self.robot.mode,
                                 'simulated': self.robot.simulated})
        result = self.agent.http.post('/agent/mapping-map', payload, timeout=30)
        sums = {k: hashlib.sha256(v.read_bytes()).hexdigest() for k, v in files.items()}
        if not (result.get('integrity') or {}).get('ok'):
            raise RuntimeError('registry integrity check failed')
        return result.get('map_version_id'), sums

    # ------------------------------------------------------------ command execution
    def operate(self, c, session, cid):
        action = c['action']
        if action in ('START', 'RESUME') and self.real_mode:
            err = self.real_admission_error()
            if err is not None:
                return 'FAILED', {}, f'real mapping admission refused: {err}', None
        if action == 'START':
            self.plan = dict(c.get('plan') or {'mode': 'NEW_MAP'})
            if self.plan.get('mode') != 'NEW_MAP':
                return 'FAILED', {}, 'CONTINUE_MAP pose-graph loading is not implemented in this worker', None
            self.status = 'STARTING'
            self.goal = None
            self.attempted.clear()
            self.outcomes = []; self.recorded = set(); self.last_decision = None; self.repositions = 0; self.decisions = []
            self.stop_reason = None
            self.geofence_rejected = 0
            self.started_mono = time.monotonic()
            session.mkdir()
            nav = self.robot._nav2_goals()
            if self.robot.active is not None or nav['publishers'] not in (0, 1) or nav['active_count'] not in (None, 0):
                return 'UNKNOWN', {}, 'Nav2 slot unavailable', None
            self.launch(session)
        if action in ('START', 'RESUME'):
            if action == 'RESUME':
                self.status = 'STARTING'
            ready = self.wait(lambda: self.ready() and self.nav_idle() and self.agent.connected, 15)
            if ready:
                self.hold = None
                self.status = 'MAPPING'
            return ('OK' if ready else 'UNKNOWN'), dict(slam_running=ready, frontier_running=ready), (
                'SLAM map and Frontier candidates observed' if ready else 'ROS readiness timed out'), None
        if action == 'SAVE':
            directory = session / ('save-' + cid)
            outcome, evidence = self.save_map(directory)
            files = {'dir': str(directory)}
            detail = 'raster and posegraph saved independently'
            if outcome == 'OK' and c.get('registry_target'):
                try:
                    mvid, sums = self.upload_saved(directory, dict(session_id=c['session_id'], command_id=cid))
                    files.update(map_version_id=mvid, sha256=sums)
                    detail += f'; registered {mvid} (UNVERIFIED)'
                except Exception as exc:
                    outcome = 'FAILED'
                    detail = f'saved locally but registry upload failed: {type(exc).__name__}: {str(exc)[:120]}'
            return outcome, evidence, detail, files
        self.status = 'PAUSING' if action == 'PAUSE' else 'STOPPING'
        terminal = self.halt_goal()
        if action == 'STOP':
            self.stop_processes()
        self.status = ('PAUSED' if action == 'PAUSE' else 'IDLE') if terminal else 'UNKNOWN'
        self.hold = None
        return ('OK' if terminal else 'UNKNOWN'), dict(
            goal_terminal=bool(terminal), frontier_paused=bool(terminal),
            frontier_stopped=action == 'STOP' and not self.processes), (
            'owned goal and controller terminal or never accepted' if terminal else 'goal or controller outcome unresolved'), None

    def reconcile(self):
        """Evidence for clearing an UNKNOWN session (operator RECONCILE). Never resumes anything."""
        self.halt_goal()
        self.stop_processes()
        names = {n for n, _ in self.robot.get_node_names_and_namespaces()}
        graph_clear = (not names & {'slam_toolbox', 'fleet_frontier_candidates', 'explore_node', 'explore'}
                       and not self.robot.count_publishers('/fleet/frontier_candidates')
                       and all(i.node_name != 'slam_toolbox' for i in self.robot.get_publishers_info_by_topic('/map')))
        idle = self.robot.manual_idle_evidence() if hasattr(self.robot, 'manual_idle_evidence') else {}
        goal_terminal = (self.robot.active is None and self.nav_idle() and idle.get('ok') is True
                         and (self.goal is None or self.goal['status'] in GOAL_DONE))
        evidence = dict(processes_stopped=not self.processes, graph_clear=bool(graph_clear), goal_terminal=bool(goal_terminal))
        ok = all(evidence.values())
        return ('OK' if ok else 'FAILED'), evidence, (
            'owned processes stopped, graph clear, no active goal' if ok else 'reconciliation evidence incomplete: '
            + ', '.join(k for k, v in evidence.items() if not v))

    def execute(self, c):
        sid, cid, action = c.get('session_id'), c.get('command_id'), c.get('action')
        if action == 'RECONCILE':
            return self.execute_reconcile(c)
        if (self.status == 'UNKNOWN' or self.state.get('pending') or c.get('kind') != 'mapping'
                or c.get('robot_id') != self.agent.robot_id or c.get('expires_at', 0) <= time.time()
                or type(c.get('epoch')) is not int
                or not all(isinstance(x, str) and re.fullmatch('[0-9a-f]{32}', x) for x in (sid, cid))):
            return
        expected = {'START': ('IDLE',), 'RESUME': ('PAUSED',), 'SAVE': ('PAUSED',), 'PAUSE': ('MAPPING',), 'STOP': ('MAPPING', 'PAUSED')}
        if self.status not in expected.get(action, ()):
            return
        if action != 'START' and (sid, c['epoch']) != (self.state.get('session_id'), self.state.get('epoch')):
            return
        ref = dict(session_id=sid, command_id=cid)
        if self.request('accept', **ref).get('accepted') is not True:
            return
        self.state.update(session_id=sid, epoch=c['epoch'], pending=cid)
        write_json(self.path, self.state)
        session = self.root / sid
        try:
            outcome, evidence, detail, files = self.operate(c, session, cid)
            if self.goal:
                write_json(session / ('goal-' + self.goal['command_id'] + '.json'), self.goal.copy())
        except Exception as exc:
            outcome, evidence, detail, files = 'UNKNOWN', {}, type(exc).__name__ + ': ' + str(exc), None
            if action in ('START', 'RESUME'):
                self.status = 'UNKNOWN'
        self.detail = detail
        self.state.update(last_command=cid, last_outcome=outcome, evidence=evidence)
        write_json(self.path, self.state)
        if action == 'START' and outcome != 'OK':
            # A start that did not become ready leaves nothing running behind (owned processes only).
            self.halt_goal()
            self.stop_processes()
            self.status = 'UNKNOWN'
        result = self.request('result', **ref, outcome=outcome, evidence=evidence, detail=detail, files=files)
        expected_result = 'COMPLETED' if outcome == 'OK' else 'FAILED'
        if outcome == 'UNKNOWN' or result.get('command', {}).get('status') != expected_result:
            raise RuntimeError('reconciliation required')
        self.state['pending'] = None
        if action == 'STOP':
            self.state['session_id'] = None
        write_json(self.path, self.state)
        self.fence = time.monotonic() + 3

    def execute_reconcile(self, c):
        sid, cid = c.get('session_id'), c.get('command_id')
        if (self.status != 'UNKNOWN' or c.get('kind') != 'mapping' or c.get('robot_id') != self.agent.robot_id
                or c.get('expires_at', 0) <= time.time()
                or not all(isinstance(x, str) and re.fullmatch('[0-9a-f]{32}', x) for x in (sid, cid))):
            return
        ref = dict(session_id=sid, command_id=cid)
        if self.request('accept', **ref).get('accepted') is not True:
            return
        try:
            outcome, evidence, detail = self.reconcile()
        except Exception as exc:
            outcome, evidence, detail = 'FAILED', {}, 'reconcile error: ' + type(exc).__name__
        result = self.request('result', **ref, outcome=outcome, evidence=evidence, detail=detail, files=None)
        if outcome == 'OK' and (result.get('command') or {}).get('status') == 'COMPLETED':
            self.state.update(session_id=None, pending=None, last_command=cid, last_outcome='RECONCILED', evidence=evidence)
            write_json(self.path, self.state)
            self.goal = None
            self.status, self.detail = 'IDLE', 'reconciled by operator'

    def stop_frontier(self):
        """SLAM(첫 번째 소유 프로세스)은 남기고 Frontier 후보 노드만 끝낸다."""
        while len(self.processes) > 1:
            stop_owned(self.processes[-1])
            self.processes.pop()

    def enter_hold(self, why):
        """안전 보류(2026-11-27 v4 후보): *주행만* 멈추고 세션과 SLAM 을 유지한다.

        배경: 배포본은 맵핑 중 어떤 안전 조건이든 잠깐 어긋나면 세션을 UNKNOWN 으로 만들고 SLAM 프로세스를 끝내 지도가 사라졌다.
        동작: 소유 Nav2 목표를 취소하고 종료를 확인한 뒤, 상태는 MAPPING 으로 보고하되 새 목표를 만들지 않는다. 운영자는 PAUSE →
        SAVE 로 지도를 저장한다. 보류는 조건이 회복돼도 스스로 풀리지 않는다(PAUSE 뒤 명시적 RESUME 만, 그때는 엄격한 검사).
        안전 근거: Gate·Watchdog 의 판단은 바꾸지 않는다. 목표가 없고 보류 중에는 목표를 보내지 않으므로(frontier_allowed False)
        Watchdog 도 주행을 허가하지 않는다. 목표 종료를 증명하지 못하면 보류하지 않고 UNKNOWN 으로 처리한다."""
        self.hold = why
        if not self.halt_goal():
            self.lose_session(f'safety hold requested but the owned goal is not terminal: {why}')
            return
        if self.goal and self.state.get('session_id'):
            try:
                write_json(self.root / self.state['session_id'] / ('goal-' + self.goal['command_id'] + '.json'), self.goal.copy())
            except OSError:
                pass
        cause = self.watchdog_cause()
        self.detail = f'SAFETY HOLD (driving stopped, SLAM kept): {why}{f" [watchdog: {cause}]" if cause else ""} — PAUSE then SAVE'
        self.state.update(hold_reason=why)
        write_json(self.path, self.state)

    def watchdog_cause(self):
        """웹에 보이는 사유 보강: Watchdog 의 PENDING 래치 사유 또는 최근 10 s 안의 trip 사유(없으면 None). 표시용이며 판단에 쓰지 않는다."""
        report = getattr(self.robot, 'motion_watchdog', None)
        data = report[1] if report and isinstance(report[1], dict) else {}
        latched = (data.get('motion_hold') or {}).get('latched') if isinstance(data.get('motion_hold'), dict) else None
        if latched:
            return latched
        when = data.get('fault_wall_time')
        if isinstance(when, (int, float)) and 0 <= time.time() - when <= 10.0 and isinstance(data.get('last_fault'), str):
            return data['last_fault']
        return None

    def lose_session(self, why):
        self.status = 'UNKNOWN'
        self.hold = None
        terminal = self.halt_goal()
        self.stop_frontier()
        kept = bool(self.processes) and self.processes[0].poll() is None
        # 2026-11-27 v4: SLAM 은 남긴다(주행 명령을 내지 않는다). RECONCILE 전에 로봇에서 지도를 저장할 수 있다.
        self.detail = why + (' — SLAM kept: save the map on the robot before RECONCILE' if kept else '')
        if self.goal and self.state.get('session_id'):
            try:   # keep the per-goal journal consistent with what Nav2 finally reported
                write_json(self.root / self.state['session_id'] / ('goal-' + self.goal['command_id'] + '.json'), self.goal.copy())
            except OSError:
                pass
        self.state.update(last_outcome='UNKNOWN', goal_terminal=bool(terminal), lost_reason=why)
        write_json(self.path, self.state)

    def supervise(self):
        """맵핑·일시정지 세션의 감시 한 번(2026-11-27 v4 후보에서 run 의 본문을 분리).

        UNKNOWN(복구 필요): 서버·Lease 갱신 상실, 모터 경로 이상, SLAM·Frontier 종료, 목표 결과 불명, 목록 밖 사유, 목표 제공 오류.
        안전 보류(HOLD_REASONS): Watchdog·Gate·센서·모드의 일시/안전 차단 — 주행만 멈추고 세션·SLAM 유지.
        PAUSED 에서는 Watchdog 이 차단돼도 세션을 유지한다(저장 가능)."""
        if time.monotonic() >= self.fence:
            self.lose_session('server/lease renewal lost')
        elif not self.motor_path_safe():
            self.lose_session('motor path unlocked during mapping')
        elif any(p.poll() is not None for p in self.processes):
            self.lose_session('owned SLAM or Frontier process exited')
        elif self.goal and self.goal['status'] == 'RECONCILIATION_REQUIRED':
            self.lose_session('owned goal outcome unknown')
        elif self.status == 'MAPPING' and getattr(self, 'hold', None) is None:
            err = None
            if not self.watchdog_ready():
                err = 'WATCHDOG_NOT_AUTHORIZED'
            elif self.real_mode:
                err = self.real_admission_error(maintaining=True)
            if err is not None:
                if err.startswith(HOLD_REASONS):
                    self.enter_hold(err)
                else:
                    self.lose_session(f'real safety admission lost: {err}')
                return
            try:
                self.offer()
            except Exception as exc:
                self.lose_session('goal offer failed: ' + type(exc).__name__)

    def run(self):
        try:
            while not self.finished.wait(.15):
                if self.status == 'UNKNOWN':
                    if len(self.processes) > 1:
                        self.lose_session(self.detail or 'unknown state')
                    try:     # only an operator RECONCILE command is accepted while UNKNOWN
                        reply = self.request('poll', session_id=self.state.get('session_id')) if self.agent.connected else {}
                        command = reply.get('command')
                        if command and command.get('action') == 'RECONCILE':
                            self.execute(command)
                    except Exception:
                        pass
                    continue
                try:
                    sent = time.monotonic()
                    # While a session runs, a hung server must not hold this loop past the fence (the fence check
                    # below runs only after the poll returns): poll timeout <= time left on the fence.
                    t_out = max(0.2, min(2.0, self.fence - sent)) if self.status in ('MAPPING', 'PAUSED') else 2.0
                    reply = self.request('poll', timeout=t_out, session_id=self.state.get('session_id')) if self.agent.connected else {}
                    if reply.get('renew') is True:
                        # Fence from the request SEND time, capped by the Lease's remaining time on the server:
                        # motion stops at the Lease expiry instead of up to 3 s after it.
                        valid = reply.get('renew_valid_s')
                        valid = float(valid) if isinstance(valid, (int, float)) and valid == valid else 3.0
                        self.fence = sent + max(0.0, min(3.0, valid))
                    if reply.get('command'):
                        self.execute(reply['command'])
                except Exception as exc:
                    if self.state.get('pending'):
                        self.lose_session('command outcome unconfirmed: ' + type(exc).__name__)
                if self.status in ('MAPPING', 'PAUSED'):
                    self.supervise()
        finally:
            if self.processes:
                if self.status != 'UNKNOWN':
                    self.lose_session('agent shutting down')
                self.stop_processes()                 # Agent 종료 때는 SLAM 도 끝낸다(주인 없는 프로세스를 남기지 않는다)

    def close(self):
        self.finished.set()
        self.thread.join(timeout=19)
