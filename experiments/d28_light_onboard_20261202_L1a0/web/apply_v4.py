#!/usr/bin/env python3
"""[D28 v4] v3에 ① 그래프 조회 캐시(CPU) ② 웹 초기화(RESET) ③ 위치·계획·목표 표시를 더한다. 사용: apply_v4.py <v3를 복사한 폴더>"""
import sys
from pathlib import Path
root = Path(sys.argv[1]); PARTS = Path(__file__).resolve().parent / 'v4_parts'
A = root / 'agent/limo_robot_agent/limo_robot_agent'
S = root / 'server/fleet_server'


def sub(path, old, new, n=1):
    s = path.read_text()
    assert s.count(old) == n, (path.name, old[:70], s.count(old))
    path.write_text(s.replace(old, new))


# ================================================================ Agent: ROS 어댑터
R = A / 'ros_adapter.py'
sub(R, "import collections, json, math, threading, time, uuid\n", "import collections, json, math, os, signal, threading, time, uuid\n")
sub(R, "    def enable_onboard(self, allow_motion=False):\n", "    def enable_onboard(self, allow_motion=False, slam_respawn=False):\n")
sub(R, "        self.create_timer(1.0, self._check_base, callback_group=group, clock=steady)\n",
    "        self.create_timer(1.0, self._check_base, callback_group=group, clock=steady)\n" + (PARTS / 'ros_setup.txt').read_text())
sub(R, "    def onboard_motor(self):\n", (PARTS / 'ros_methods.txt').read_text() + "    def onboard_motor(self):\n")
sub(R, "        output, problem = self.onboard_motor()\n        temp = throttle = None\n", "        output, problem = self.onboard_motor_cached()           # 그래프 조회는 캐시 스레드가 한다\n        temp = throttle = None\n")
sub(R, "        return {'profile': 'onboard', 'motor': motor, 'safety': safety, 'pkg_temp_c': temp, 'throttle_count': throttle}\n",
    "        return {'profile': 'onboard', 'motor': motor, 'safety': safety, 'pkg_temp_c': temp, 'throttle_count': throttle,\n"
    "                'reset_count': self.onboard_reset_count, 'slam_reset': self.onboard_slam_respawn,\n"
    "                'graph_facts': self.onboard_facts_info()}\n")
sub(R, "            **({'onboard': self.onboard_report()} if self.onboard else {}),\n",
    "            **({'onboard': self.onboard_report(), 'nav': self.onboard_nav()} if self.onboard else {}),\n")

N = A / 'agent_node.py'
sub(N, "    tmp.declare_parameter('onboard_allow_motion', False)", "    tmp.declare_parameter('onboard_slam_respawn', False)     # [D28 v4] launch가 slam_toolbox를 respawn으로 띄운다고 선언 → 초기화가 SLAM을 재시작\n    tmp.declare_parameter('onboard_allow_motion', False)")
sub(N, "    onboard_allow_motion = g('onboard_allow_motion') is True\n", "    onboard_allow_motion = g('onboard_allow_motion') is True\n    onboard_slam_respawn = g('onboard_slam_respawn') is True\n    if onboard_slam_respawn and not onboard_mapping:\n        sys.exit('onboard_slam_respawn requires onboard_mapping')\n")
sub(N, "        robot.enable_onboard(allow_motion=onboard_allow_motion)\n", "        robot.enable_onboard(allow_motion=onboard_allow_motion, slam_respawn=onboard_slam_respawn)\n")
sub(N, "'onboard_allow_motion': onboard_allow_motion}", "'onboard_allow_motion': onboard_allow_motion, 'onboard_slam_reset': onboard_slam_respawn}")

# ================================================================ Agent: 작업기
W = A / 'onboard_mapping_worker.py'
sub(W, "import json\nimport subprocess\n", "import json\nimport re\nimport subprocess\n")
sub(W, """        output, problem = self.robot.onboard_motor()
        return dict(super().snapshot()""", """        output, problem = self.robot.onboard_motor_cached()
        return dict(super().snapshot()""")
sub(W, "        return self.robot.onboard_motor()[1] is None\n", '''        problem = self.robot.onboard_motor_cached()[1]
        if problem == 'GRAPH_FACTS_STALE':        # 그래프 조회가 잠깐 늦은 것만으로는 세션을 잃지 않는다(권한은 이미 보류). 6 s 넘게 죽어 있으면 상실
            return self.robot.onboard_facts(max_age=6.0) is not None
        return problem is None
''')
old_start = W.read_text().index("    def stack_problem(self):")
old_end = W.read_text().index("    def explore_names(self):")
s = W.read_text()
s = s[:old_start] + '''    def stack_problem(self, fresh=False):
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

''' + s[old_end:]
W.write_text(s)
sub(W, """        problem = self.stack_problem()
        if problem:
            raise RuntimeError('onboard stack not ready: ' + problem)""", """        problem = self.stack_problem(fresh=True)
        if problem:
            raise RuntimeError('onboard stack not ready: ' + problem)""")
sub(W, """            problem = self.stack_problem()
            if problem is None and not self.nav_idle():""", """            problem = self.stack_problem(fresh=True)
            if problem is None and not self.nav_idle():""")
sub(W, """        unmet = self.stack_problem()
        if unmet:""", """        unmet = self.stack_problem()
        if unmet == 'GRAPH_FACTS_STALE' and self.robot.onboard_facts(max_age=6.0) is not None:
            unmet = None                                 # 권한은 이미 false(보류). 6 s 넘게 낡아야 상실로 본다
        if unmet:""")
sub(W, "    # ------------------------------------------------------------ 비상정지(정지 방향 전용)\n", (PARTS / 'worker_reset.txt').read_text() + "    # ------------------------------------------------------------ 비상정지(정지 방향 전용)\n")

# ================================================================ 서버
P = S / 'mapping.py'
sub(P, "          'SAVE': {'PAUSED'}, 'STOP': {'MAPPING', 'PAUSED'}, 'RECONCILE': {'UNKNOWN'}}",
    "          'SAVE': {'PAUSED'}, 'STOP': {'MAPPING', 'PAUSED'}, 'RECONCILE': {'UNKNOWN'},\n          'RESET': {'IDLE', 'STOPPED', 'PAUSED'}}      # [D28 v4] 초기화: 로봇이 멈춘 상태에서만")
sub(P, "SAVE='SAVING', STOP='STOPPING', RECONCILE='RECONCILING')", "SAVE='SAVING', STOP='STOPPING', RECONCILE='RECONCILING', RESET='RESETTING')")
sub(P, "SAVE='PAUSED', STOP='STOPPED', RECONCILE='STOPPED')", "SAVE='PAUSED', STOP='STOPPED', RECONCILE='STOPPED', RESET='STOPPED')")
sub(P, "    'RECONCILE': ('processes_stopped', 'graph_clear', 'goal_terminal'),\n}", "    'RECONCILE': ('processes_stopped', 'graph_clear', 'goal_terminal'),\n    # [D28 v4] 초기화: 탐색기 종료·목표 종료·비용지도 비움. SLAM 재시작 여부는 evidence 'slam_map_reset'와 detail에만 남는다(선택 기능).\n    'RESET': ('explorer_stopped', 'goal_terminal', 'costmaps_cleared'),\n}")
sub(P, "COMMAND_TTL_S = 20.0\n", "COMMAND_TTL_S = 20.0\nRESET_TTL_S = 90.0           # 초기화는 탐색기 종료 + SLAM 재시작 + 비용지도 비우기를 한 명령으로 하므로 더 길다\n")
sub(P, """            if action == 'START':
                self._mapping_real_block(robot_id)                # real-robot block first: its reason must stay visible
                self.require_ready(robot_id, 'mapping START')     # Phase 4: profile flag, or always for a real Agent
""", """            if action == 'START':
                self._mapping_real_block(robot_id)                # real-robot block first: its reason must stay visible
                self.require_ready(robot_id, 'mapping START')     # Phase 4: profile flag, or always for a real Agent
            if action == 'RESET':
                # 초기화는 온보드 Agent 전용이다(SIM 작업기는 구현하지 않는다). 이동 없는 동작이라 START의 모터·LiDAR 검사는 하지 않지만
                # 작업기 신선도·재조정, Lease·역할, 명령 ID, Nav2 유휴 증거는 아래 공통 경로에서 그대로 요구한다.
                self._mapping_real_block(robot_id)
                if not self._onboard_profile(robot_id):
                    raise ApiError(409, 'reset_unsupported', 'reset is available for the onboard mapping profile only')
""")
sub(P, """                        or (action != 'START' and command['session_id'] != body.get('session_id'))
""", """                        or (action not in ('START', 'RESET') and command['session_id'] != body.get('session_id'))
""")
sub(P, """            if state['state'] not in STABLE[action]:
                raise ApiError(409, 'operation_state_conflict', state['state'])
            r = self._mapping_worker_robot(robot_id, allow_stop=(action == 'STOP'))
""", """            if state['state'] not in STABLE[action]:
                raise ApiError(409, 'operation_state_conflict', state['state'])
            fresh = action == 'START' or (action == 'RESET' and state['state'] in ('IDLE', 'STOPPED'))   # 이어갈 세션이 없으면 새 세션 ID
            r = self._mapping_worker_robot(robot_id, allow_stop=(action == 'STOP'))
            if action == 'RESET':
                self._require_mapping_slot_free(robot_id, r, 'RESUME')       # Nav2 유휴·외부 목표 없음 증거
""")
sub(P, """            elif action != 'START' and (body.get('session_id') != state.get('session_id') or state['epoch'] != lease['epoch']):
                raise ApiError(409, 'session_conflict', 'current session and lease required')
            sid = uuid.uuid4().hex if action == 'START' else state['session_id']
""", """            elif not fresh and (body.get('session_id') != state.get('session_id') or state['epoch'] != lease['epoch']):
                raise ApiError(409, 'session_conflict', 'current session and lease required')
            sid = uuid.uuid4().hex if fresh else state['session_id']
""")
sub(P, "                           expires_at=time.time() + COMMAND_TTL_S, registry_target=target,", "                           expires_at=time.time() + (RESET_TTL_S if action == 'RESET' else COMMAND_TTL_S), registry_target=target,")
sub(P, """                           last_save=state.get('last_save') if action != 'START' else None,
                           registered=state.get('registered') if action != 'START' else None,
                           owned_goal=state.get('owned_goal') if action != 'START' else None,""", """                           last_save=state.get('last_save') if not fresh else None,
                           registered=state.get('registered') if not fresh else None,
                           owned_goal=state.get('owned_goal') if not fresh else None,""")
# 초기화 명령·세션은 이어갈 계획이 없다(None). 이전 세션의 plan이 남으면 같은 키의 중복 요청이 idempotency_conflict가 된다.
sub(P, "plan=plan if action == 'START' else state.get('plan'))", "plan=plan if action == 'START' else (None if action == 'RESET' else state.get('plan')))", 2)
sub(P, "            if action in ('STOP', 'RECONCILE') and outcome == 'OK':\n                s['owned_goal'] = None\n", "            if action in ('STOP', 'RECONCILE', 'RESET') and outcome == 'OK':\n                s['owned_goal'] = None\n")

# ================================================================ 화면
J = S / 'static/mapping_panel.js'
sub(J, "RECONCILE: ['UNKNOWN'] };", "RECONCILE: ['UNKNOWN'], RESET: ['IDLE', 'STOPPED', 'PAUSED'] };")
sub(J, "    RECONCILING: '상태 조정 중',\n", "    RECONCILING: '상태 조정 중', RESETTING: '초기화 중',\n")
sub(J, "      else if (!STABLE[a].includes(st)) why = `현재 상태 ${st}에서 불가`;\n", "      else if (a === 'RESET' && !ctx.onboard) why = '온보드 Agent 전용';\n      else if (!STABLE[a].includes(st)) why = `현재 상태 ${st}에서 불가`;\n")
sub(J, "      lidarWait: lidarWait(robot),\n", "      lidarWait: lidarWait(robot),\n      onboard: isOnboard(robot),\n")
sub(J, "['STARTING', 'MAPPING', 'PAUSING', 'PAUSED', 'SAVING', 'STOPPING']", "['STARTING', 'MAPPING', 'PAUSING', 'PAUSED', 'SAVING', 'STOPPING', 'RESETTING']")
sub(J, "    if (action === 'STOP' && !window.confirm(", """    if (action === 'RESET') {
      const slam = robot.agent && robot.agent.onboard_slam_reset === true;
      if (!window.confirm('초기화: 탐색을 끝내고 전역·지역 비용지도를 지웁니다(비용지도에 기억된 낮은 장애물도 사라집니다).\\n'
          + (slam ? 'SLAM 지도와 지도 시작점도 새로 시작합니다. 저장하지 않은 지도는 사라집니다.' : '이 설정에서는 SLAM 지도와 시작점은 유지됩니다(SLAM 재시작 미설정).')
          + '\\n초기화 뒤 첫 이동 전에 로봇 주변을 눈으로 확인하세요. 계속할까요?')) return;
      if (isOnboard(robot) && motorOutput(robot) !== 'LOCKED'
          && !window.confirm(`모터 출력이 ${motorOutput(robot)} 입니다. 로봇이 정지해 있고 주변이 안전한지 현장에서 확인했습니까?`)) return;
    }
    if (action === 'STOP' && !window.confirm(""")
sub(S / 'static/index.html', '<button class="danger" id="webMapSTOP" disabled type="button">STOP</button>',
    '<button class="danger" id="webMapSTOP" disabled type="button">STOP</button>\n<button class="danger" id="webMapRESET" disabled type="button" title="PAUSED·STOPPED에서 탐색기 종료 + 비용지도 비우기(+SLAM 재시작)">초기화 (RESET)</button>')
M = S / 'static/map_view.js'
sub(M, """      if (robot && robot.state && robot.state.pose) {
        const p = robot.state.pose;
        const st=robot.state;""", """      if (robot && robot.state && robot.state.pose && onboardLive(robot)) {
        // [D28 v4] 온보드 라이브 SLAM: 검증된 등록 지도가 없으므로 위치를 그대로 쓴다. 초기화(reset_count)가 바뀌면 이동 궤적을 비운다.
        const p = robot.state.pose, key = (robot.state.onboard || {}).reset_count;
        if (this.liveKey !== key) { this.liveKey = key; this.trails[robot.robot_id] = []; }
        if (robot.state_age_s != null && robot.state_age_s <= 3 && p.frame_id === 'map' && p.status === 'OK' && Number.isFinite(p.x) && Number.isFinite(p.y)) {
          const list = this.trails[robot.robot_id] || (this.trails[robot.robot_id] = []);
          const last = list[list.length - 1];
          if (!last || Math.hypot(p.x - last[0], p.y - last[1]) > 0.04) { list.push([p.x, p.y]); if (list.length > 600) list.shift(); }
        }
      } else if (robot && robot.state && robot.state.pose) {
        const p = robot.state.pose;
        const st=robot.state;""")
sub(M, """        const drawPose = spatialPoseKnown ? pose : liveSlamPose;
""", """        const livePose = (!spatialPoseKnown && !liveSlamPose && r && onboardLive(r) && r.online && r.state_age_s != null && r.state_age_s <= 3
                          && pose && pose.frame_id === 'map' && pose.status === 'OK' && Number.isFinite(pose.x) && Number.isFinite(pose.y)) ? pose : null;
        const drawPose = spatialPoseKnown ? pose : (liveSlamPose || livePose);
        // [D28 v4] 온보드: Agent가 보낸 전역 계획(≤40점)과 목표(계획 끝점). 5 s보다 낡았으면 그리지 않는다.
        const nav = r && onboardLive(r) && r.online && r.state_age_s != null && r.state_age_s <= 3 && this.layers.plan ? (r.state.nav || {}) : {};
        if (nav.plan && Array.isArray(nav.plan.points) && nav.plan.points.length > 1 && nav.plan.age_s <= 5) {
          c.save(); c.strokeStyle = '#22d3ee'; c.lineWidth = 2.6 / v.zoom; c.beginPath();
          nav.plan.points.forEach((pt, i) => (i === 0 ? c.moveTo(pt[0], pt[1]) : c.lineTo(pt[0], pt[1]))); c.stroke(); c.restore();
        }
        if (nav.goal && Number.isFinite(nav.goal.x) && Number.isFinite(nav.goal.y) && nav.goal.age_s <= 5) {
          c.save(); c.translate(nav.goal.x, nav.goal.y); c.strokeStyle = '#facc15'; c.lineWidth = 2.4 / v.zoom;
          c.beginPath(); c.arc(0, 0, 9 / v.zoom, 0, Math.PI * 2); c.moveTo(-14 / v.zoom, 0); c.lineTo(14 / v.zoom, 0); c.moveTo(0, -14 / v.zoom); c.lineTo(0, 14 / v.zoom); c.stroke(); c.restore();
        }
""")
sub(M, "          const fill = !r.online ? '#8795a6' : fault ? '#ff4d4f' : (spatialPoseKnown ? '#459dff' : '#38bdf8');", "          const fill = !r.online ? '#8795a6' : fault ? '#ff4d4f' : (spatialPoseKnown ? '#459dff' : '#38bdf8');   // 온보드 라이브 위치도 하늘색(검증 지도 위치 아님)")
sub(M, "    update(robot, missions) {", """    update(robot, missions) {""")
s = M.read_text()
marker = "(function"
# onboardLive 헬퍼: 파일 맨 앞쪽 IIFE 안에 선언(첫 'class MapView' 앞)
cls = s.index('class ')
helper = "  // [D28 v4] 온보드 Agent(라이브 SLAM) 판별. 서버·Agent가 함께 켠 프로파일 선언만 본다.\n  function onboardLive(robot) { return !!(robot && robot.agent && robot.agent.mapping_profile === 'onboard'); }\n\n  "
M.write_text(s[:cls] + helper + s[cls:])
print('applied v4')
