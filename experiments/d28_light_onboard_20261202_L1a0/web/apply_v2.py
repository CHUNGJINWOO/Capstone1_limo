#!/usr/bin/env python3
"""[D28 v2] v1 후보에 '임무 권한 신호 + LOCKED/ARMED 두 프로파일 + guarded limo_base 확인'을 더한다. 사용: apply_v2.py <v1을 복사한 폴더>"""
import sys
from pathlib import Path
root = Path(sys.argv[1])
A = root / 'agent/limo_robot_agent/limo_robot_agent'
S = root / 'server/fleet_server'


def sub(path, old, new, n=1):
    s = path.read_text()
    assert s.count(old) == n, (path.name, old[:70], s.count(old))
    path.write_text(s.replace(old, new))


# ================================================================ Agent: ROS 입출력
R = A / 'ros_adapter.py'
sub(R, """    def enable_onboard(self):
        from std_msgs.msg import Bool
""", """    def enable_onboard(self, allow_motion=False):
        from std_msgs.msg import Bool
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
""")
sub(R, """        self._cancel_cli = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
""", """        self._cancel_cli = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        # 임무 권한(10 Hz)과 하위 드라이버 보호 모드 확인(1 Hz). HTTP 스레드와 무관한 별도 callback group.
        self.onboard_allow_motion = allow_motion is True
        self.authority_source = None                 # 작업기가 넣는 판정 함수. 없으면 항상 false
        self._auth_lock = threading.Lock()
        self._auth_last = False
        self._base_check = None                      # (확인 시각, guarded_motion=true 여부)
        self._bool_type, self._get_parameters = ParameterType.PARAMETER_BOOL, GetParameters
        group = MutuallyExclusiveCallbackGroup()
        self._auth_pub = self.create_publisher(Bool, '/safety/authority', 1)
        self._base_cli = self.create_client(GetParameters, '/limo_base/get_parameters', callback_group=group)
        steady = Clock(clock_type=ClockType.STEADY_TIME)    # sim time과 무관하게 벽시계 10 Hz
        self.create_timer(0.1, self.publish_authority, callback_group=group, clock=steady)
        self.create_timer(1.0, self._check_base, callback_group=group, clock=steady)

    def publish_authority(self, force_false=False):
        \"\"\"판정과 발행을 한 잠금 안에서 한다(낡은 true가 false 뒤에 나가지 않게). 보류는 false를 명시적으로 보낸다.\"\"\"
        with self._auth_lock:
            value = False
            if force_false is not True and self.authority_source is not None:
                try:
                    value = self.authority_source() is True
                except Exception:
                    value = False
            self._auth_last = value
            self._auth_pub.publish(self._bool(data=value))

    def _check_base(self):
        if not self._base_cli.service_is_ready():
            self._base_check = None
            return
        self._base_cli.call_async(self._get_parameters.Request(names=['guarded_motion'])).add_done_callback(self._on_base)

    def _on_base(self, future):
        try:
            v = future.result().values
            ok = len(v) == 1 and v[0].type == self._bool_type and v[0].bool_value is True
        except Exception:
            ok = False
        self._base_check = (time.monotonic(), ok)

    def base_guarded(self):
        \"\"\"True/False = 최근 3 s 안의 get_parameters 결과, None = 확인하지 못함.\"\"\"
        c = self._base_check
        return None if c is None or not 0 <= time.monotonic() - c[0] <= 3.0 else c[1]

    def onboard_motor(self):
        \"\"\"(실제 모터 출력 'LOCKED'|'ARMED'|'UNKNOWN', 문제 코드 또는 None). None일 때만 이 구성의 맵핑 조건을 만족한다.\"\"\"
        try:
            pubs = self.get_publishers_info_by_topic('/cmd_vel')
            locked = self.get_publishers_info_by_topic('/cmd_vel_locked')
            subs = self.get_subscriptions_info_by_topic('/cmd_vel')
        except Exception:
            return 'UNKNOWN', 'GRAPH_QUERY_FAILED'

        def only(infos, name):
            return len(infos) == 1 and infos[0].node_name == name and infos[0].node_namespace == '/'
        status, age = self.safety_status()
        declared = status.get('motor_output') if status is not None and age is not None and 0 <= age <= 1.0 else None
        if declared == 'ARMED':
            if not self.onboard_allow_motion:
                return 'ARMED', 'MOTOR_DRIVE_NOT_APPROVED'
            if not only(pubs, 'light_safety'):
                return 'ARMED', 'CMD_VEL_PUBLISHER_NOT_ONLY_LIGHT_SAFETY'
            if not only(subs, 'limo_base'):
                return 'ARMED', 'CMD_VEL_SUBSCRIBER_NOT_ONLY_LIMO_BASE'
            if self.base_guarded() is not True:
                return 'ARMED', 'LIMO_BASE_NOT_GUARDED'
            return 'ARMED', None
        output = 'ARMED' if pubs else 'UNKNOWN'
        if declared != 'LOCKED':
            return output, 'SAFETY_STATUS_STALE_OR_MISSING' if declared is None else 'SAFETY_OUTPUT_UNKNOWN'
        if pubs:
            return output, 'CMD_VEL_HAS_PUBLISHER'
        if not only(locked, 'light_safety'):
            return 'UNKNOWN', 'CMD_VEL_LOCKED_PUBLISHER_NOT_ONLY_LIGHT_SAFETY'
        if subs:                                       # 실제 /odom을 내는 보호 모드 limo_base 하나만 허용
            if not only(subs, 'limo_base'):
                return 'LOCKED', 'CMD_VEL_SUBSCRIBER_NOT_ONLY_LIMO_BASE'
            if self.base_guarded() is not True:
                return 'LOCKED', 'LIMO_BASE_NOT_GUARDED'
        return 'LOCKED', None
""")
sub(R, """        mp, _ = self._motor_path_status()
        temp = throttle = None
""", """        output, problem = self.onboard_motor()
        temp = throttle = None
""")
sub(R, "'stall_suspect': status.get('stall_suspect') is True, ", "'stall_suspect': status.get('stall_suspect') is True, 'authority': status.get('authority') is True, 'origin_fresh': status.get('origin_fresh') is True, ")
sub(R, """        return {'profile': 'onboard_motor_locked', 'motor_path': mp, 'cmd_vel_subscribers': self.count_subscribers('/cmd_vel'),
                'safety': safety, 'pkg_temp_c': temp, 'throttle_count': throttle}
""", """        motor = {'output': output, 'problem': problem, 'allow_motion': self.onboard_allow_motion, 'base_guarded': self.base_guarded(),
                 'cmd_vel_subscribers': self.count_subscribers('/cmd_vel'), 'authority': self._auth_last}
        return {'profile': 'onboard', 'motor': motor, 'safety': safety, 'pkg_temp_c': temp, 'throttle_count': throttle}
""")
if '\nimport threading\n' not in R.read_text() and 'import collections, json, math, threading' not in R.read_text():
    raise SystemExit('ros_adapter must import threading')

# ================================================================ Agent: 시작 인자
N = A / 'agent_node.py'
sub(N, """    onboard_mapping, onboard_explore_params = bool(g('onboard_mapping')), g('onboard_explore_params')
""", """    onboard_mapping, onboard_explore_params = bool(g('onboard_mapping')), g('onboard_explore_params')
    onboard_allow_motion = g('onboard_allow_motion') is True
    if onboard_allow_motion and not onboard_mapping:
        sys.exit('onboard_allow_motion requires onboard_mapping')
""")
sub(N, """    tmp.declare_parameter('onboard_explore_params', '')
""", """    tmp.declare_parameter('onboard_explore_params', '')
    tmp.declare_parameter('onboard_allow_motion', False)     # [D28] 모터 출력(ARMED)에서의 맵핑 허용. 사용자 구동 승인 뒤에만 true
""")
sub(N, "        robot.enable_onboard()\n", "        robot.enable_onboard(allow_motion=onboard_allow_motion)\n")
sub(N, "**({'mapping_profile': 'onboard_motor_locked'} if onboard_mapping else {}), ",
    "**({'mapping_profile': 'onboard', 'onboard_allow_motion': onboard_allow_motion} if onboard_mapping else {}), ")

# ================================================================ 서버
M = S / '__main__.py'
sub(M, """    onboard_locked_mapping: bool = False   # [D28] 온보드 Agent의 '모터 출력 잠금 맵핑'을 받는다(기본 꺼짐)
""", """    onboard_locked_mapping: bool = False   # [D28] 온보드 Agent의 '모터 출력 잠금 맵핑'을 받는다(기본 꺼짐)
    onboard_allow_motion: bool = False     # [D28] 모터 출력(ARMED)에서의 온보드 맵핑도 받는다(기본 꺼짐, 사용자 구동 승인)
""")
sub(M, """    s.add_argument('--require-operating-mode',""", """    s.add_argument('--onboard-allow-motion', action='store_true', help='D28: also accept onboard mapping while the motor output is ARMED (user drive approval; needs --onboard-locked-mapping and the Agent flag)')
    s.add_argument('--require-operating-mode',""")
sub(M, "onboard_locked_mapping=a.onboard_locked_mapping,", "onboard_locked_mapping=a.onboard_locked_mapping, onboard_allow_motion=a.onboard_allow_motion,")
sub(M, """    for x in addrs: check_bind_address(x)""", """    if a.onboard_allow_motion and not a.onboard_locked_mapping:
        sys.exit('--onboard-allow-motion requires --onboard-locked-mapping')
    for x in addrs: check_bind_address(x)""")
P = S / 'mapping.py'
sub(P, "agent.get('mapping_profile') == 'onboard_motor_locked'", "agent.get('mapping_profile') == 'onboard'")
sub(P, """        \"\"\"[D28] START·RESUME에만 쓰는 증거: 새 상태에서 모터 출력 잠금, 안전 계층 정상. 없으면 사유(정지 요청에는 보지 않는다).\"\"\"""",
    """        \"\"\"[D28] START·RESUME에만 쓰는 증거: 새 상태에서 Agent의 모터 경로 판정 통과, 안전 계층 정상. ARMED는 서버·Agent 둘 다
        구동 허용으로 띄운 경우만. 없으면 사유(정지 요청에는 보지 않는다).\"\"\"""")
sub(P, """        if report.get('motor_path') != 'LOCKED' or report.get('cmd_vel_subscribers') != 0:
            return 'MOTOR_OUTPUT_NOT_LOCKED'
""", """        motor = report.get('motor') if isinstance(report.get('motor'), dict) else {}
        output = motor.get('output')
        if 'problem' not in motor or output not in ('LOCKED', 'ARMED'):
            return str(motor.get('problem') or 'MOTOR_PATH_UNKNOWN')[:80]
        if motor['problem'] is not None:
            return str(motor['problem'])[:80]
        if output == 'ARMED' and not (getattr(self.cfg, 'onboard_allow_motion', False) is True
                                      and (r.get('agent') or {}).get('onboard_allow_motion') is True):
            return 'MOTOR_DRIVE_NOT_APPROVED'
""")
sub(P, """        if safety.get('motor_output') != 'LOCKED':
            return 'SAFETY_MOTOR_OUTPUT_NOT_LOCKED'
""", """        if safety.get('motor_output') != output:
            return 'SAFETY_MOTOR_OUTPUT_MISMATCH'
""")

# ================================================================ 화면
J = S / 'static/mapping_panel.js'
sub(J, "robot.agent.mapping_profile === 'onboard_motor_locked'", "robot.agent.mapping_profile === 'onboard'")
sub(J, """    const locked = o.motor_path === 'LOCKED' && o.cmd_vel_subscribers === 0;
    add('모터 출력', locked ? '잠금 (/cmd_vel 발행·구독 없음)' : `잠금 미확인: 경로 ${o.motor_path || 'UNKNOWN'}, /cmd_vel 구독 ${o.cmd_vel_subscribers ?? '?'}`, locked ? 'ok' : 'bad');
""", """    const m = o.motor || {};
    const output = m.output === 'LOCKED' || m.output === 'ARMED' ? m.output : 'UNKNOWN';
    const fine = m.problem === null && output !== 'UNKNOWN';
    add('모터 출력', !fine ? `${output} · 조건 미충족: ${m.problem || '미확인'}`
      : output === 'ARMED' ? 'ARMED — 모터 구동 활성(바퀴가 움직일 수 있음)' : 'LOCKED — 바퀴에 닿지 않음',
      !fine ? 'bad' : output === 'ARMED' ? 'warn' : 'ok');
    add('하위 드라이버 보호', m.base_guarded === true ? 'limo_base guarded_motion=true 확인'
      : m.base_guarded === false ? 'limo_base guarded_motion=false' : m.cmd_vel_subscribers === 0 ? '/cmd_vel 구독자 없음(드라이버 확인 안 됨)' : '확인하지 못함',
      m.base_guarded === true ? 'ok' : (m.cmd_vel_subscribers === 0 && output === 'LOCKED') ? 'warn' : 'bad');
    add('임무 권한', `${m.authority === true ? 'Agent가 허용 신호 발행 중' : '보류(false) — 최종 출력 0'} · Agent 구동 허용 설정 ${m.allow_motion === true ? '켜짐' : '꺼짐'}`,
      m.authority === true && output === 'ARMED' ? 'warn' : '');
""")
sub(J, """      add('안전 계층', `${f.state}${f.reason ? ' · ' + f.reason : ''} · 출력 ${f.motor_output}${fresh ? '' : ` · 오래됨(${num(f.age_s, 1) ?? '?'} s)`}`,
        fresh && f.latched === false && f.motor_output === 'LOCKED' ? 'ok' : 'bad');
""", """      add('안전 계층', `${f.state}${f.reason ? ' · ' + f.reason : ''} · 출력 ${f.motor_output} · 권한 ${f.authority ? '받음' : '없음'}${fresh ? '' : ` · 오래됨(${num(f.age_s, 1) ?? '?'} s)`}`,
        fresh && f.latched === false && f.motor_output === output ? 'ok' : 'bad');
""")
sub(J, """    if (h) { if (!h.dataset.base) h.dataset.base = h.textContent; h.textContent = on ? '온보드 자동 맵핑 · 모터 출력 잠금(구동 허가 아님)' : h.dataset.base; }
""", """    const out = motorOutput(robot);
    if (h) {
      if (!h.dataset.base) h.dataset.base = h.textContent;
      h.textContent = !on ? h.dataset.base : out === 'ARMED' ? '온보드 자동 맵핑 · 모터 구동 활성(ARMED)'
        : out === 'LOCKED' ? '온보드 자동 맵핑 · 모터 출력 잠금(LOCKED)' : '온보드 자동 맵핑 · 모터 출력 미확인';
      h.className = on && out === 'ARMED' ? 'bad' : '';
    }
""")
sub(J, """  /** [D28] 온보드 상태 줄.""", """  function motorOutput(robot) {
    const o = robot && robot.state && robot.state.onboard;
    return (o && o.motor && o.motor.output) || 'UNKNOWN';
  }

  /** [D28] 온보드 상태 줄.""")
sub(J, """    busy = true; lastErr = ''; lastRejected = ''; render();
""", """    if ((action === 'START' || action === 'RESUME') && isOnboard(robot) && motorOutput(robot) !== 'LOCKED'
        && !window.confirm(`모터 출력이 ${motorOutput(robot)} 입니다. ${action} 하면 로봇이 스스로 움직일 수 있습니다. 현장 정지 담당과 물리 비상정지를 확인했습니까?`)) return;
    busy = true; lastErr = ''; lastRejected = ''; render();
""")
sub(J, "  return { isOnboard, onboardLines, ", "  return { isOnboard, motorOutput, onboardLines, ")

# ================================================================ 작업기
W = A / 'onboard_mapping_worker.py'
sub(W, """- 모터 출력이 잠긴 상태(기존 locked(): /cmd_vel 발행·구독 없음, /cmd_vel_locked 발행)에서만 시작·재개·유지한다. 구동 허가는 만들지 않는다.
""", """- 모터 경로 판정(robot.onboard_motor())을 통과할 때만 시작·재개·유지한다.
  LOCKED(기본): /cmd_vel 발행자 없음, 구독자는 없거나 guarded limo_base 하나. ARMED: Agent를 onboard_allow_motion:=true로 띄운 경우만,
  /cmd_vel 발행자는 light_safety 하나, 구독자는 guarded limo_base 하나.
- 임무 권한(/safety/authority 10 Hz)은 'MAPPING + 처리 중 명령 없음 + 갱신 fence 안 + 스택 정상 + 탐색기 생존'일 때만 true, 그 밖은 false.
  Agent가 죽거나 멈추면 신호가 끊겨 light_safety가 래치한다. 새 감시 프로세스는 만들지 않는다.
""")
sub(W, """        super().__init__(robot, agent, state_dir, slam_params=None)
""", """        self._stack_since = None
        super().__init__(robot, agent, state_dir, slam_params=None)
        robot.authority_source = self.authority_value
""")
sub(W, """        return dict(super().snapshot(), profile='onboard_motor_locked', frontier_candidates=None,
                    safety_ok=self.safety_problem() is None, safety_problem=self.safety_problem(), motor_locked=self.locked())
""", """        output, problem = self.robot.onboard_motor()
        return dict(super().snapshot(), profile='onboard', frontier_candidates=None, safety_ok=self.safety_problem() is None,
                    safety_problem=self.safety_problem(), motor_output=output, motor_problem=problem)

    def locked(self):
        \"\"\"기반 run loop의 유지 조건: 모터 경로 판정 통과(LOCKED 또는 승인된 ARMED).\"\"\"
        return self.robot.onboard_motor()[1] is None

    def authority_value(self):
        return (self.status == 'MAPPING' and not self.state.get('pending') and bool(self.state.get('session_id'))
                and self.stop_reason is None and time.monotonic() < self.fence
                and len(self.processes) == 1 and self.processes[0].poll() is None and self.stack_problem() is None)
""")
sub(W, """        if status.get('latched') is not False:
            return 'SAFETY_LATCHED:' + str(status.get('reason'))[:80]
        if status.get('motor_output') != 'LOCKED':
            return 'SAFETY_MOTOR_OUTPUT_NOT_LOCKED'
        return None
""", """        if status.get('latched') is not False:
            return 'SAFETY_LATCHED:' + str(status.get('reason'))[:80]
        return None
""")
sub(W, """        if not self.locked():
            return 'MOTOR_PATH_NOT_LOCKED'
        problem = self.safety_problem()
""", """        motor = self.robot.onboard_motor()[1]
        if motor:
            return motor
        if self.robot.count_publishers('/safety/authority') != 1:
            return 'AUTHORITY_PUBLISHER_NOT_UNIQUE'
        problem = self.safety_problem()
""")
sub(W, """        stable = {'since': None}
""", """        self.robot.publish_authority(force_false=True)      # 상태를 바꾼 뒤 즉시 보류를 알린다(타이머를 기다리지 않음)
        stable = {'since': None}
""")
sub(W, """        if self.stop_reason:
            now = time.monotonic()
""", """        unmet = self.stack_problem()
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
""")
sub(W, """            self.estop_seen = time.monotonic()
            self.robot.publish_estop()             # true만 발행한다. 해제는 로봇에서만.
""", """            self.estop_seen = time.monotonic()
            self.robot.publish_estop()             # true만 발행한다. 해제는 로봇에서만.
            self.robot.publish_authority(force_false=True)
""")
sub(W, """                                                             'basis': 'onboard launch slam_toolbox (LiDAR only; Depth is costmap only)'}},
""", """                                                             'basis': 'onboard launch slam_toolbox (LiDAR only; Depth is costmap only)'}},
                                 'motor_output': self.robot.onboard_motor()[0],
""")
print('applied v2')
