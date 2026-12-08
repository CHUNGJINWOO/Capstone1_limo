"""[D28] 경량 온보드 자동 맵핑 작업기: 기존 MappingWorker의 명령·journal·Lease fence·UNKNOWN/RECONCILE·저장을 그대로 쓴다.

다른 점
- SLAM·Nav2는 로봇의 launch가 소유한다. 이 작업기는 띄우지도 끄지도 않는다.
- 탐색기(explore_lite)만 이 작업기가 소유한다. explore_lite는 기동 즉시 탐색을 시작하므로 START 때 띄우고 STOP 때 끝낸다.
- PAUSE·STOP은 /explore/resume=false와 NavigateToPose 전체 취소(정지 방향)를 함께 보내고, 목표·컨트롤러가 끝난 증거를 확인한다.
- 모터 경로 판정(robot.onboard_motor())을 통과할 때만 시작·재개·유지한다.
  LOCKED(기본): /cmd_vel 발행자 없음, 구독자는 없거나 guarded limo_base 하나. ARMED: Agent를 onboard_allow_motion:=true로 띄운 경우만,
  /cmd_vel 발행자는 light_safety 하나, 구독자는 guarded limo_base 하나.
- 임무 권한(/safety/authority 10 Hz)은 'MAPPING + 처리 중 명령 없음 + 갱신 fence 안 + 스택 정상 + 탐색기 생존'일 때만 true, 그 밖은 false.
  Agent가 죽거나 멈추면 신호가 끊겨 light_safety가 래치한다. 새 감시 프로세스는 만들지 않는다.
- /safety/status(최종 안전 계층)가 낡았거나 래치면 맵핑을 UNKNOWN으로 끝낸다. 자동 재개는 없다.
"""
import base64
import hashlib
import json
import re
import subprocess
import time
from pathlib import Path

from .local_process import spawn_owned, write_json
from .mapping_worker import MappingWorker, executable

EXPLORE_NODES = {'explore_node', 'explore', 'explore_lite', 'fleet_frontier_candidates'}
SAFETY_MAX_AGE_S = 1.0
IDLE_STABLE_S = 1.0


class OnboardMappingWorker(MappingWorker):
    def __init__(self, robot, agent, state_dir, explore_params=None, explore_command=None, map_saver_command=None):
        # 기반 클래스가 작업 thread를 바로 시작하므로 필요한 속성을 먼저 둔다.
        self.explore_params = explore_params
        self.explore_command = list(explore_command) if explore_command else None
        self.estop_seen = None
        self._stack_since = None
        super().__init__(robot, agent, state_dir, slam_params=None)
        robot.authority_source = self.authority_value
        self.tools_error = None
        try:
            if self.explore_command is None:
                self.explore_command = [str(executable('explore_lite', 'explore'))]
            self.map_saver = map_saver_command or executable('nav2_map_server', 'map_saver_cli')
        except Exception as exc:                    # START 실패로 보고한다(대체 실행 파일로 몰래 바꾸지 않는다)
            self.tools_error = f'{type(exc).__name__}: {exc}'

    def snapshot(self):
        output, problem = self.robot.onboard_motor_cached()
        return dict(super().snapshot(), profile='onboard', frontier_candidates=None, safety_ok=self.safety_problem() is None,
                    safety_problem=self.safety_problem(), motor_output=output, motor_problem=problem)

    def locked(self):
        """기반 run loop의 유지 조건: 모터 경로 판정 통과(LOCKED 또는 승인된 ARMED)."""
        problem = self.robot.onboard_motor_cached()[1]
        if problem == 'GRAPH_FACTS_STALE':        # 그래프 조회가 잠깐 늦은 것만으로는 세션을 잃지 않는다(권한은 이미 보류). 6 s 넘게 죽어 있으면 상실
            return self.robot.onboard_facts(max_age=6.0) is not None
        return problem is None

    def authority_value(self):
        return (self.status == 'MAPPING' and not self.state.get('pending') and bool(self.state.get('session_id'))
                and self.stop_reason is None and time.monotonic() < self.fence
                and len(self.processes) == 1 and self.processes[0].poll() is None and self.stack_problem() is None)

    # ------------------------------------------------------------ 조건
    def safety_problem(self):
        status, age = self.robot.safety_status()
        if status is None or age is None or not 0 <= age <= SAFETY_MAX_AGE_S:
            return 'SAFETY_STATUS_STALE_OR_MISSING'
        if status.get('latched') is not False:
            return 'SAFETY_LATCHED:' + str(status.get('reason'))[:80]
        return None

    def stack_problem(self, fresh=False):
        """맵핑 조건 점검. 기본은 그래프 사실 캐시(최신성 1.5 s, 낡으면 미충족)를 쓴다. START·RESUME 승인 직전만 fresh=True로 직접 조회한다."""
        if fresh:
            motor = self.robot.onboard_motor()[1]
            auth_pubs = self.robot.count_publishers('/safety/authority')
            slam_only = self.single_node(self.robot.get_publishers_info_by_topic('/map'), 'slam_toolbox')
            nav_ready = self.robot.nav.server_is_ready()
        else:
            f = self.robot.onboard_facts()
            if f is None:
                return 'GRAPH_FACTS_STALE'
            motor, auth_pubs, slam_only, nav_ready = f[1][1], f[2], f[3], f[4]
        if motor:
            return motor
        if auth_pubs != 1:
            return 'AUTHORITY_PUBLISHER_NOT_UNIQUE'
        problem = self.safety_problem()
        if problem:
            return problem
        if (self.robot._age('map') if self.robot._age('map') is not None else float('inf')) >= 10:   # slam map_update_interval 1 s
            return 'MAP_STALE_OR_MISSING'
        if not slam_only:
            return 'MAP_PUBLISHER_NOT_SLAM_TOOLBOX'
        if not nav_ready:
            return 'NAV2_NOT_READY'
        return None

    def explore_names(self):
        return {name for name, _ in self.robot.get_node_names_and_namespaces()} & EXPLORE_NODES

    def ready(self):
        return (len(self.processes) == 1 and self.processes[0].poll() is None and self.stack_problem() is None
                and self.robot.explore_resume_subscribers() == 1)

    # ------------------------------------------------------------ 탐색기
    def launch(self, session):
        if self.tools_error:
            raise RuntimeError('mapping tools unavailable: ' + self.tools_error)
        problem = self.stack_problem(fresh=True)
        if problem:
            raise RuntimeError('onboard stack not ready: ' + problem)
        if self.explore_names() or self.robot.explore_resume_subscribers():
            raise RuntimeError('an explorer is already running (launch must not start explore)')
        sim = str(self.robot._use_sim_time()).lower()
        cmd = list(self.explore_command) + ['--ros-args']
        if self.explore_params:
            cmd += ['--params-file', self.explore_params]
        cmd += ['-p', 'use_sim_time:=' + sim]
        with (session / 'explore.log').open('x') as log:
            self.processes.append(spawn_owned(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=log))
        write_json(session / 'processes.json', [{'pid': self.processes[-1].pid, 'cmd': [str(x) for x in cmd]}])

    def halt_goal(self):
        """정지 방향: 탐색 중지 + NavigateToPose 전체 취소. 목표·컨트롤러 종료가 이어서 관찰돼야 True."""
        self.robot.publish_authority(force_false=True)      # 상태를 바꾼 뒤 즉시 보류를 알린다(타이머를 기다리지 않음)
        stable = {'since': None}

        def idle():
            nav = self.robot._nav2_goals()
            quiet = (nav['publishers'] == 1 and nav['active_count'] == 0 and self.robot.active is None and self.follow_path_terminal())
            stable['since'] = (stable['since'] or time.monotonic()) if quiet else None
            return stable['since'] is not None and time.monotonic() - stable['since'] >= IDLE_STABLE_S

        sent = {'t': 0.0}

        def drive_stop():
            if time.monotonic() - sent['t'] >= 0.5:
                sent['t'] = time.monotonic()
                self.robot.explore_resume(False)
                self.robot.cancel_all_navigation()
            return idle()

        return self.wait(drive_stop, 8)

    def operate(self, c, session, cid):
        action = c['action']
        if action not in ('START', 'RESUME'):
            return super().operate(c, session, cid)
        self.status = 'STARTING'
        if action == 'START':
            self.plan = dict(c.get('plan') or {'mode': 'NEW_MAP'})
            if self.plan.get('mode') != 'NEW_MAP':
                return 'FAILED', {}, 'CONTINUE_MAP is not implemented in this worker', None
            self.goal = None
            self.attempted.clear()
            self.outcomes = []; self.recorded = set(); self.last_decision = None; self.repositions = 0; self.decisions = []
            self.stop_reason = None
            self.geofence_rejected = 0
            if self.plan.get('geofence'):
                return 'FAILED', {}, 'geofence is not enforced by explore_lite; remove it', None
            self.started_mono = time.monotonic()
            session.mkdir()
            nav = self.robot._nav2_goals()
            if self.robot.active is not None or nav['publishers'] != 1 or nav['active_count'] != 0:
                return 'UNKNOWN', {}, 'Nav2 slot not proven idle', None
            self.launch(session)                    # explore_lite는 뜨면 바로 탐색한다
        else:
            problem = self.stack_problem(fresh=True)
            if problem is None and not self.nav_idle():
                problem = 'NAV2_NOT_IDLE'
            if problem:
                return 'UNKNOWN', {}, 'cannot resume: ' + problem, None
            self.stop_reason = None
        ready = self.wait(lambda: self.ready() and self.agent.connected, 15)
        if ready:
            if action == 'RESUME':
                self.robot.explore_resume(True)     # 모든 조건을 확인한 뒤 한 번만
            self.status = 'MAPPING'
        return ('OK' if ready else 'UNKNOWN'), dict(slam_running=ready, frontier_running=ready), (
            'onboard SLAM map and explorer observed' if ready else 'onboard stack readiness timed out: ' + str(self.stack_problem())), None

    def offer(self):
        """목표는 explore_lite가 낸다. 여기서는 유지 조건(안전 상태·시간·배터리)만 본다."""
        problem = self.safety_problem()
        if problem:
            self.lose_session('safety: ' + problem)
            return
        if self.stop_reason is None:
            reason = self.limit_reached()
            if reason and reason != 'MAX_GOALS':
                self.stop_reason = reason           # 탐색만 멈춘다. PAUSE·SAVE·STOP은 운영자가 정한다.
                self.last_decision = {'decision': 'STOP', 'reason': reason}
        unmet = self.stack_problem()
        if unmet == 'GRAPH_FACTS_STALE' and self.robot.onboard_facts(max_age=6.0) is not None:
            unmet = None                                 # 권한은 이미 false(보류). 6 s 넘게 낡아야 상실로 본다
        if unmet:                                    # 권한은 이미 false. 1 s 이상 이어지면 UNKNOWN(조용한 자동 재개를 막는다)
            self._stack_since = self._stack_since or time.monotonic()
            if time.monotonic() - self._stack_since >= 1.0:
                self._stack_since = None
                self.lose_session('stack: ' + unmet)
                return
        else:
            self._stack_since = None
        if self.stop_reason:
            now = time.monotonic()
            if now - getattr(self, '_limit_sent', 0.0) >= 1.0:
                self._limit_sent = now
                self.robot.explore_resume(False)
                self.robot.cancel_all_navigation()

    def reconcile(self):
        halted = self.halt_goal()
        self.stop_processes()
        gone = self.wait(lambda: not self.explore_names(), 5)
        evidence = dict(processes_stopped=not self.processes, graph_clear=bool(gone), goal_terminal=bool(halted))
        ok = all(evidence.values())
        return ('OK' if ok else 'FAILED'), evidence, (
            'explorer stopped, no active goal' if ok else 'reconciliation evidence incomplete: '
            + ', '.join(k for k, v in evidence.items() if not v))

    def execute_reconcile(self, c):
        # 서버만 UNKNOWN일 수 있다(이 작업기가 명령을 받기 전에 증거가 끊김). 기존 규칙은 IDLE 작업기가 RECONCILE을 무시해
        # 빠져나올 길이 없었다. 흔적이 없는 IDLE이면 UNKNOWN으로 바꿔 같은 정지 증거(탐색기·목표 없음)를 확인하고 보고한다.
        if (self.status == 'IDLE' and not self.processes and not self.state.get('session_id') and not self.state.get('pending')
                and c.get('kind') == 'mapping' and c.get('robot_id') == self.agent.robot_id and c.get('expires_at', 0) > time.time()):
            self.status = 'UNKNOWN'
            self.detail = 'server requested reconciliation for a session this worker never ran'
        return super().execute_reconcile(c)

    # ------------------------------------------------------------ [D28 v4] 초기화(RESET): PAUSED·STOPPED·IDLE에서만
    def execute(self, c):
        if c.get('action') != 'RESET':
            return super().execute(c)
        sid, cid = c.get('session_id'), c.get('command_id')
        # 기반 execute와 같은 검사. 다른 점: IDLE(세션 없음)에서도 새 세션 ID로 받는다(START와 같은 방식). PAUSED면 현재 세션·Lease가 같아야 한다.
        if (self.status not in ('IDLE', 'PAUSED') or self.state.get('pending') or c.get('kind') != 'mapping'
                or c.get('robot_id') != self.agent.robot_id or c.get('expires_at', 0) <= time.time() or type(c.get('epoch')) is not int
                or not all(isinstance(x, str) and re.fullmatch('[0-9a-f]{32}', x) for x in (sid, cid))):
            return
        if self.status == 'PAUSED' and (sid, c['epoch']) != (self.state.get('session_id'), self.state.get('epoch')):
            return
        ref = dict(session_id=sid, command_id=cid)
        if self.request('accept', **ref).get('accepted') is not True:
            return
        self.state.update(session_id=sid, epoch=c['epoch'], pending=cid)
        write_json(self.path, self.state)
        try:
            outcome, evidence, detail = self.reset_all()
        except Exception as exc:
            outcome, evidence, detail = 'UNKNOWN', {}, type(exc).__name__ + ': ' + str(exc)[:120]
        self.detail = detail
        self.state.update(last_command=cid, last_outcome=outcome, evidence=evidence)
        write_json(self.path, self.state)
        if outcome != 'OK':
            self.status = 'UNKNOWN'                  # 일부만 지워졌을 수 있다 → 운영자 RECONCILE(탐색기·목표 정지 증거) 뒤 다시
        result = self.request('result', **ref, outcome=outcome, evidence=evidence, detail=detail, files=None)
        if outcome != 'OK' or (result.get('command') or {}).get('status') != 'COMPLETED':
            raise RuntimeError('reconciliation required')
        self.state.update(session_id=None, pending=None)
        write_json(self.path, self.state)
        self.goal = None
        self.status = 'IDLE'
        self.robot.onboard_reset_count += 1

    def reset_all(self):
        """탐색기 종료 → (SLAM 재시작) → 비용지도 비우기. 모터 구동 없음. 각 단계의 증거를 남기고 하나라도 못 하면 UNKNOWN."""
        self.status = 'RESETTING'
        self.robot.publish_authority(force_false=True)
        halted = self.halt_goal()
        self.stop_processes()
        gone = self.wait(lambda: not self.explore_names(), 5)
        ev = dict(explorer_stopped=bool(gone and not self.processes), goal_terminal=bool(halted))
        if not all(ev.values()):
            return 'UNKNOWN', ev, 'explorer or navigation goal did not stop'
        note = 'SLAM 지도는 유지(onboard_slam_respawn 꺼짐)'
        slam_reset = False
        if self.robot.onboard_slam_respawn:
            pids = self.robot.slam_pids()
            if len(pids) != 1:
                return 'UNKNOWN', ev, f'slam_toolbox process count is {len(pids)}, expected 1'
            old, killed_at = pids[0], time.monotonic()
            self.robot.stop_slam(old)

            trace = {}

            def new_slam():
                now = self.robot.slam_pids()
                map_t = self.robot.t.get('map')
                pubs = self.robot.get_publishers_info_by_topic('/map')
                trace.update(pids=now, old_gone=old not in now, map_new=map_t is not None and map_t > killed_at,
                             map_pubs=[f'{i.node_namespace}{i.node_name}' for i in pubs])
                return (now and old not in now and map_t is not None and map_t > killed_at
                        and self.single_node(pubs, 'slam_toolbox'))
            slam_reset = bool(self.wait(new_slam, 45))
            ev['slam_map_reset'] = slam_reset
            if not slam_reset:
                return 'UNKNOWN', ev, 'slam_toolbox did not come back with a new map (launch respawn missing?) last=' + json.dumps(trace)[:160]
            note = 'SLAM 지도·시작점 새로 시작'
        cleared = self.robot.clear_costmaps(10)
        ev['costmaps_cleared'] = bool(cleared)
        if not cleared:
            return 'UNKNOWN', ev, 'costmap clear service did not answer (' + note + ')'
        return 'OK', ev, '탐색기 종료, 전역·지역 비용지도 비움, ' + note

    # ------------------------------------------------------------ 비상정지(정지 방향 전용)
    def request(self, action, timeout=2.0, **fields):
        reply = super().request(action, timeout=timeout, **fields)
        if action == 'poll' and isinstance(reply, dict) and reply.get('estop'):
            self.estop_seen = time.monotonic()
            self.robot.publish_estop()             # true만 발행한다. 해제는 로봇에서만.
            self.robot.publish_authority(force_false=True)
            self.robot.explore_resume(False)
            self.robot.cancel_all_navigation()
        return reply

    # ------------------------------------------------------------ 저장 업로드(증거 문구만 이 구성에 맞춤)
    def upload_saved(self, directory, ref):
        files = {'yaml': Path(directory) / 'map.yaml', 'pgm': Path(directory) / 'map.pgm',
                 'posegraph': Path(directory) / 'graph.posegraph', 'data': Path(directory) / 'graph.data'}
        payload = dict(robot_id=self.agent.robot_id, agent_boot_id=self.agent.boot_id, **ref,
                       yaml_b64=base64.b64encode(files['yaml'].read_bytes()).decode('ascii'),
                       pgm_b64=base64.b64encode(files['pgm'].read_bytes()).decode('ascii'),
                       posegraph_b64=base64.b64encode(files['posegraph'].read_bytes()).decode('ascii'),
                       posegraph_data_b64=base64.b64encode(files['data'].read_bytes()).decode('ascii'),
                       evidence={'sensors': {'slam_raster': {'lidar': True, 'depth': False, 'memory': False,
                                                             'basis': 'onboard launch slam_toolbox (LiDAR only; Depth is costmap only)'}},
                                 'motor_output': self.robot.onboard_motor()[0],
                                 'field_verification': 'UNVERIFIED', 'robot_mode': self.robot.mode,
                                 'simulated': self.robot.simulated})
        result = self.agent.http.post('/agent/mapping-map', payload, timeout=30)
        sums = {k: hashlib.sha256(v.read_bytes()).hexdigest() for k, v in files.items()}
        if not (result.get('integrity') or {}).get('ok'):
            raise RuntimeError('registry integrity check failed')
        return result.get('map_version_id'), sums
