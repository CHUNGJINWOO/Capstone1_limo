#!/usr/bin/env python3
"""[D28] 단일 구성 사본에 온보드 맵핑 연결을 더한다. 각 치환은 정확히 1곳. 사용: apply_onboard.py <fleet_control 사본>"""
import sys
from pathlib import Path
root = Path(sys.argv[1])
A = root / 'agent/limo_robot_agent/limo_robot_agent'
S = root / 'server/fleet_server'


def sub(path, old, new):
    s = path.read_text()
    assert s.count(old) == 1, (path.name, old[:70], s.count(old))
    path.write_text(s.replace(old, new))


# ---------------------------------------------------------------- Agent: ROS 입출력
R = A / 'ros_adapter.py'
sub(R, """    # ------------------------------------------------------------ subscriptions
""", """    # ------------------------------------------------------------ [D28] 온보드 맵핑 입출력(켠 경우에만 만든다)
    onboard = False

    def enable_onboard(self):
        from std_msgs.msg import Bool
        from action_msgs.srv import CancelGoal
        self.onboard = True
        self._safety = None
        self._bool = Bool
        self._cancel_type = CancelGoal
        self.create_subscription(String, '/safety/status', self._on_safety_status, 10)
        self._explore_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self._estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self._cancel_cli = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')

    def _on_safety_status(self, msg):
        try:
            d = json.loads(msg.data) if len(msg.data) <= 4000 else None
        except ValueError:
            d = None
        with self.lock:
            self._safety = (time.monotonic(), d) if isinstance(d, dict) else None

    def safety_status(self):
        with self.lock:
            s = self._safety
        return (None, None) if s is None else (s[1], time.monotonic() - s[0])

    def explore_resume(self, on):
        self._explore_pub.publish(self._bool(data=bool(on)))

    def explore_resume_subscribers(self):
        return self.count_subscribers('/explore/resume')

    def publish_estop(self):
        self._estop_pub.publish(self._bool(data=True))      # 정지만. false는 어떤 경로에서도 발행하지 않는다.

    def cancel_all_navigation(self):
        \"\"\"NavigateToPose의 모든 목표 취소(0 UUID·0 시각 = 전체). 정지 방향 요청이며 결과는 상태 토픽으로 확인한다.\"\"\"
        if not self._cancel_cli.service_is_ready():
            return False
        self._cancel_cli.call_async(self._cancel_type.Request())
        return True

    def onboard_report(self):
        \"\"\"웹에 보일 온보드 상태: 안전 계층, 모터 잠금, 온도·스로틀, 오류. 값이 없으면 None(정상으로 채우지 않는다).\"\"\"
        status, age = self.safety_status()
        mp, _ = self._motor_path_status()
        temp = throttle = None
        try:
            for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
                if (zone / 'type').read_text().strip() == 'x86_pkg_temp':
                    temp = int((zone / 'temp').read_text()) / 1000.0
                    break
        except (OSError, ValueError):
            pass
        try:
            throttle = int(Path('/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_count').read_text())
        except (OSError, ValueError):
            pass
        safety = None
        if status is not None:
            safety = {'state': str(status.get('state'))[:40], 'latched': status.get('latched') if type(status.get('latched')) is bool else None,
                      'reason': str(status.get('reason'))[:120], 'stall_suspect': status.get('stall_suspect') is True, 'motor_output': str(status.get('motor_output'))[:16], 'age_s': round(age, 2)}
        return {'profile': 'onboard_motor_locked', 'motor_path': mp, 'cmd_vel_subscribers': self.count_subscribers('/cmd_vel'),
                'safety': safety, 'pkg_temp_c': temp, 'throttle_count': throttle}

    # ------------------------------------------------------------ subscriptions
""")
sub(R, """            'errors': errs,
""", """            'errors': errs,
            **({'onboard': self.onboard_report()} if self.onboard else {}),
""")
src = R.read_text()
if '\nfrom pathlib import Path\n' not in src:
    sub(R, 'import collections, json, math, threading, time, uuid\n', 'import collections, json, math, threading, time, uuid\nfrom pathlib import Path\n')

# ---------------------------------------------------------------- Agent: 시작 조건과 연결
N = A / 'agent_node.py'
sub(N, """    web_mapping_enabled, web_mapping_slam_params = bool(g('web_mapping_enabled')), g('web_mapping_slam_params')
""", """    web_mapping_enabled, web_mapping_slam_params = bool(g('web_mapping_enabled')), g('web_mapping_slam_params')
    onboard_mapping, onboard_explore_params = bool(g('onboard_mapping')), g('onboard_explore_params')
    if onboard_mapping and (mode != 'real' or sim or allow or web_mapping_enabled or slam_sim_enabled or manual_enabled or auto_enabled
                            or web_bench_enabled or locked_arbiter or bool(g('map_save_enabled')) or real_locked_requested or recording_enabled
                            or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0')):
        # [D28] 맵핑 스택 실행만 연다. 임무·수동·기록은 켤 수 없고 ROS는 로봇 안에만 있어야 한다. 구동 허가가 아니다.
        sys.exit('onboard_mapping requires a real Agent with missions/manual/recording/other mapping disabled, ROS_LOCALHOST_ONLY=1 and a non-zero ROS_DOMAIN_ID')
""")
sub(N, """    tmp.declare_parameter('web_mapping_slam_params', '')
""", """    tmp.declare_parameter('web_mapping_slam_params', '')
    tmp.declare_parameter('onboard_mapping', False)          # [D28] 온보드 launch가 띄운 SLAM·Nav2를 쓰는 맵핑(모터 출력 잠금에서만)
    tmp.declare_parameter('onboard_explore_params', '')
""")
sub(N, """    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(robot)
""", """    if onboard_mapping:                                      # executor가 돌기 전에 구독·발행·클라이언트를 만든다
        robot.enable_onboard()
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(robot)
""")
sub(N, "mapping_worker=web_mapping_enabled, ", "mapping_worker=web_mapping_enabled or onboard_mapping, **({'mapping_profile': 'onboard_motor_locked'} if onboard_mapping else {}), ")
sub(N, """    if map_save_enabled:
        from .map_save_worker import MapSaveWorker
""", """    if onboard_mapping:
        from .onboard_mapping_worker import OnboardMappingWorker
        agent.map_min_interval_s = 2.0                       # 지도는 바뀌어도 2 s보다 자주 올리지 않는다
        mapping = OnboardMappingWorker(robot, agent, sdir, explore_params=onboard_explore_params or None)
    if map_save_enabled:
        from .map_save_worker import MapSaveWorker
""")
C = A / 'core.py'
sub(C, """    def _maybe_upload_map(self):
""", """    map_min_interval_s = 0.0
    _map_sent_mono = -1e9

    def _maybe_upload_map(self):
        if time.monotonic() - self._map_sent_mono < self.map_min_interval_s:
            return
""")
sub(C, """        self.http.post('/agent/map', {""", """        self._map_sent_mono = time.monotonic()
        self.http.post('/agent/map', {""")

# ---------------------------------------------------------------- 서버
M = S / '__main__.py'
sub(M, """    required_topics: tuple = ()        # empty -> readiness.REQUIRED_TOPICS
""", """    required_topics: tuple = ()        # empty -> readiness.REQUIRED_TOPICS
    onboard_locked_mapping: bool = False   # [D28] 온보드 Agent의 '모터 출력 잠금 맵핑'을 받는다(기본 꺼짐)
""")
sub(M, """    s.add_argument('--require-operating-mode',""", """    s.add_argument('--onboard-locked-mapping', action='store_true', help='D28: accept mapping from an onboard real Agent only while its motor output is locked (no motion authority)')
    s.add_argument('--require-operating-mode',""")
sub(M, "require_supervisor_ready=a.require_supervisor_ready,", "require_supervisor_ready=a.require_supervisor_ready, onboard_locked_mapping=a.onboard_locked_mapping,")

sub(M, """    for x in addrs: check_bind_address(x)""", """    if a.onboard_locked_mapping and a.require_operating_mode:
        sys.exit('--onboard-locked-mapping cannot be combined with --require-operating-mode (this profile has no operating-mode selector)')
    for x in addrs: check_bind_address(x)""")

P = S / 'mapping.py'
sub(P, """    def _mapping_real_block(self, robot_id):
""", """    def _onboard_profile(self, robot_id):
        \"\"\"[D28] 서버가 옵션으로 켰고, Agent가 임무 꺼진 실차 온보드 맵핑 프로파일을 선언했을 때만 True.\"\"\"
        agent = (self.robots.get(robot_id) or {}).get('agent') or {}
        return (getattr(self.cfg, 'onboard_locked_mapping', False) is True and agent.get('mapping_profile') == 'onboard_motor_locked'
                and agent.get('mode') == 'real' and agent.get('simulated') is False and agent.get('missions_enabled') is False)

    def onboard_motion_problem(self, robot_id):
        \"\"\"[D28] START·RESUME에만 쓰는 증거: 새 상태에서 모터 출력 잠금, 안전 계층 정상. 없으면 사유(정지 요청에는 보지 않는다).\"\"\"
        r = self.robots.get(robot_id) or {}
        if not r.get('online') or not 0 <= time.time() - (r.get('state_ts') or 0) < WORKER_STALE_S:
            return 'ROBOT_STATE_STALE'
        state = r.get('state') or {}
        report = state.get('onboard') if isinstance(state.get('onboard'), dict) else {}
        if report.get('motor_path') != 'LOCKED' or report.get('cmd_vel_subscribers') != 0:
            return 'MOTOR_OUTPUT_NOT_LOCKED'
        safety = report.get('safety') if isinstance(report.get('safety'), dict) else {}
        age = safety.get('age_s')
        if not isinstance(age, (int, float)) or isinstance(age, bool) or not 0 <= age <= 1.5:
            return 'SAFETY_STATUS_STALE'
        if safety.get('latched') is not False:
            return 'SAFETY_LATCHED'
        if safety.get('motor_output') != 'LOCKED':
            return 'SAFETY_MOTOR_OUTPUT_NOT_LOCKED'
        lidar = state.get('lidar') if isinstance(state.get('lidar'), dict) else {}
        if lidar.get('status') != 'OK':
            return 'LIDAR_NOT_OK'
        return None

    def request_estop(self, robot_id, principal):
        \"\"\"[D28] 비상정지 요청(정지 방향 전용, Lease 불필요, operator·admin). Agent의 다음 맵핑 poll에 실린다. 해제 경로는 없다.\"\"\"
        from .service import ApiError
        with self.lock:
            if not self._onboard_profile(robot_id):
                raise ApiError(409, 'estop_unavailable', 'onboard mapping agent required')
            self._estop_until = dict(getattr(self, '_estop_until', {}), **{robot_id: time.monotonic() + 10.0})
            self.db.event('estop_requested', f'{principal}: emergency stop requested', robot_id, level='warning')
            r = self.robots.get(robot_id) or {}
            return {'requested': True, 'agent_online': bool(r.get('online')), 'note': '요청 접수입니다. 정지 확인이 아닙니다. 물리 비상정지를 대신하지 않습니다.'}

    def estop_pending(self, robot_id):
        return time.monotonic() < getattr(self, '_estop_until', {}).get(robot_id, 0.0)

    def _mapping_real_block(self, robot_id):
""")
sub(P, """        if agent.get('mode') == 'real' or agent.get('simulated') is False:
            raise ApiError(409, 'mapping_real_blocked', 'real-robot mapping is blocked until field safety conditions clear')

    def _mapping_worker_robot""", """        if (agent.get('mode') == 'real' or agent.get('simulated') is False) and not self._onboard_profile(robot_id):
            raise ApiError(409, 'mapping_real_blocked', 'real-robot mapping is blocked until field safety conditions clear')

    def _mapping_worker_robot""")
sub(P, """        if agent.get('simulated') is not True or agent.get('mode') not in ('mock', 'sim'):
""", """        if (agent.get('simulated') is not True or agent.get('mode') not in ('mock', 'sim')) and not self._onboard_profile(robot_id):
""")
sub(P, """            if action == 'RECONCILE':
                if body.get('session_id') != state.get('session_id'):""", """            if action in ('START', 'RESUME') and self._onboard_profile(robot_id):
                problem = self.onboard_motion_problem(robot_id)
                if problem:
                    raise ApiError(409, 'onboard_not_locked_or_unsafe', problem)
            if action == 'RECONCILE':
                if body.get('session_id') != state.get('session_id'):""")
sub(P, """                response = {'command': c if c and c['status'] == 'QUEUED' else None}
""", """                response = {'command': c if c and c['status'] == 'QUEUED' else None}
                if self.estop_pending(robot_id):
                    response['estop'] = True
""")
sub(P, """                    resp = {'command': c if mine and c['status'] == 'QUEUED' else None}
""", """                    resp = {'command': c if mine and c['status'] == 'QUEUED' else None}
                    if self.estop_pending(robot_id):
                        resp['estop'] = True
""")

D = S / 'readiness.py'
O = S / 'operating_mode.py'
sub(O, """            if target == 'MAPPING':
                self._mapping_real_block(robot_id)                  # real-robot block first: its reason must stay visible
""", """            if self._onboard_profile(robot_id):
                # [D28] 이 구성에는 Watchdog·속도 선택기가 없어 모드 전환 증거를 만들 수 없다. 맵핑은 mapping 명령으로만 한다.
                raise ApiError(409, 'mode_unsupported', 'onboard mapping profile has no operating-mode selector; use mapping START')
            if target == 'MAPPING':
                self._mapping_real_block(robot_id)                  # real-robot block first: its reason must stay visible
""")
sub(D, """        from .service import ApiError
        if not self._supervisor_required(self.robots.get(robot_id)):
""", """        from .service import ApiError
        if what.lower().startswith('mapping') and self._onboard_profile(robot_id):
            # [D28] 온보드 맵핑만: supervisor·Motion Watchdog·기존 Gate 대신 안전 계층·모터 잠금 증거를 본다. 임무·이동은 아래 기존 규칙.
            r = self.robots.get(robot_id) or {}
            problem = ('RECONCILIATION_REQUIRED' if r.get('reconciliation_required') or not r.get('reconciled') else self.onboard_motion_problem(robot_id))
            if problem:
                raise ApiError(409, 'robot_not_ready', f'{what} refused: {problem}')
            return
        if not self._supervisor_required(self.robots.get(robot_id)):
""")

H = S / 'http_api.py'
sub(H, """                m = re.fullmatch(r'/robots/([A-Za-z0-9_.-]{1,64})/map-save', sub)
""", """                m = re.fullmatch(r'/robots/([A-Za-z0-9_.-]{1,64})/estop', sub)
                if m:
                    self._body()
                    return self._send(202, fleet.request_estop(m.group(1), p.name))
                m = re.fullmatch(r'/robots/([A-Za-z0-9_.-]{1,64})/map-save', sub)
""")
# ---------------------------------------------------------------- 응답의 비유한 값(NaN 감사 W1): 브라우저가 못 읽는 JSON을 내보내지 않는다
sub(H, '''            if isinstance(body, (dict, list)): body = json.dumps(body).encode()
''', '''            if isinstance(body, (dict, list)):
                try: body = json.dumps(body, allow_nan=False).encode()
                except ValueError: body = json.dumps(_finite_only(body), allow_nan=False).encode()
''')
src = H.read_text()
anchor = '\ndef '
at = src.index(anchor, src.index('from .service import ApiError'))
H.write_text(src[:at] + '''
def _finite_only(v):
    \"\"\"NaN·Inf는 null로 바꾼다(값 없음). 정상값으로 채우지 않는다.\"\"\"
    if isinstance(v, float) and not (v - v == 0.0): return None
    if isinstance(v, dict): return {k: _finite_only(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)): return [_finite_only(x) for x in v]
    return v

''' + src[at:])

# ---------------------------------------------------------------- 화면
ST = S / 'static'
J = ST / 'mapping_panel.js'
sub(J, '''    if (!a || !(a.mode === 'real' || a.simulated === false)) return null;
''', '''    if (!a || !(a.mode === 'real' || a.simulated === false)) return null;
    if (isOnboard(robot)) return null;      // 서버·Agent가 함께 켠 온보드 모터 잠금 구성: 상태는 아래 온보드 카드가 보여준다
''')
sub(J, '''  /** The three places that keep real-robot mapping blocked''', '''  function isOnboard(robot) { return !!(robot && robot.agent && robot.agent.mapping_profile === 'onboard_motor_locked'); }

  /** [D28] 온보드 상태 줄. 값이 없으면 '미수신', 로봇이 오프라인이면 마지막 값임을 밝힌다. 정상으로 추정하지 않는다. */
  function onboardLines(robot) {
    if (!isOnboard(robot)) return [];
    const s = robot.state || {};
    const o = s.onboard || null;
    const out = [];
    const add = (label, text, tone) => out.push({ label, text, tone: robot.online ? tone : 'bad' });
    if (!robot.online) add('연결', '오프라인 — 아래는 마지막으로 받은 값', 'bad');
    if (!o) { add('온보드 상태', '미수신', 'bad'); return out; }
    const num = (v, d) => (typeof v === 'number' && Number.isFinite(v)) ? v.toFixed(d) : null;
    const locked = o.motor_path === 'LOCKED' && o.cmd_vel_subscribers === 0;
    add('모터 출력', locked ? '잠금 (/cmd_vel 발행·구독 없음)' : `잠금 미확인: 경로 ${o.motor_path || 'UNKNOWN'}, /cmd_vel 구독 ${o.cmd_vel_subscribers ?? '?'}`, locked ? 'ok' : 'bad');
    const f = o.safety;
    if (!f) add('안전 계층', '/safety/status 미수신', 'bad');
    else {
      const fresh = typeof f.age_s === 'number' && f.age_s <= 1.5;
      add('안전 계층', `${f.state}${f.reason ? ' · ' + f.reason : ''} · 출력 ${f.motor_output}${fresh ? '' : ` · 오래됨(${num(f.age_s, 1) ?? '?'} s)`}`,
        fresh && f.latched === false && f.motor_output === 'LOCKED' ? 'ok' : 'bad');
    }
    if (f && f.stall_suspect === true) add('걸림 의심', '모터 잠금 상태의 참고 표시(래치 없음)', 'warn');
    const v = num(s.battery && s.battery.voltage_v, 2);
    add('배터리', v === null ? '전압 미수신' : `${v} V (잔량 %는 제공되지 않음)`, v === null ? 'warn' : '');
    const t = num(o.pkg_temp_c, 0);
    add('CPU 온도', t === null ? '미수신' : `${t} °C${Number.isInteger(o.throttle_count) ? ` · 부팅 후 스로틀 ${o.throttle_count}회` : ''}`, t === null ? 'warn' : '');
    const errs = Array.isArray(s.errors) ? s.errors.slice(0, 8) : [];
    add('오류', errs.length ? errs.join(' / ') : '보고된 오류 없음', errs.length ? 'warn' : '');
    return out;
  }

  let estopNote = '';
  async function requestEstop() {
    const robot = deps && deps.getRobot();
    if (!robot) return;
    estopNote = '비상정지 요청 전송 중'; render();
    try {
      const r = await deps.api(`/robots/${encodeURIComponent(robot.robot_id)}/estop`, { method: 'POST', body: '{}' });
      const j = await r.json().catch(() => ({}));
      if (!r.ok) throw Error((j.error && `${j.error.code}: ${j.error.message}`) || `HTTP ${r.status}`);
      estopNote = j.agent_online ? '요청 접수 — 안전 계층 상태가 LATCHED인지 확인하세요(접수 ≠ 정지 확인)' : '요청은 접수됐지만 Agent가 오프라인입니다. 현장에서 정지하세요';
    } catch (e) { estopNote = '비상정지 요청 실패: ' + e.message + ' — 현장에서 정지하세요'; }
    render();
  }

  function renderOnboard(robot, me) {
    if (typeof document === 'undefined' || !document.body) return;
    const on = isOnboard(robot);
    document.body.classList.toggle('onboard-profile', on);
    const card = el('webMapCard');
    if (!card) return;
    const h = card.querySelector('h2');
    if (h) { if (!h.dataset.base) h.dataset.base = h.textContent; h.textContent = on ? '온보드 자동 맵핑 · 모터 출력 잠금(구동 허가 아님)' : h.dataset.base; }
    let box = el('webMapOnboard');
    if (!box) {
      box = document.createElement('div'); box.id = 'webMapOnboard';
      box.innerHTML = '<button type="button" id="webMapESTOP" class="danger">비상정지 요청 (정지 전용 · 해제는 로봇에서)</button><p id="webMapEstopNote" class="small" role="status"></p><ul id="webMapOnboardList" class="small"></ul>';
      card.insertBefore(box, el('webMapStatus'));
      el('webMapESTOP').addEventListener('click', requestEstop);
    }
    box.hidden = !on;
    el('webMapESTOP').disabled = !(me && (me.role === 'operator' || me.role === 'admin'));
    el('webMapEstopNote').textContent = estopNote;
    el('webMapOnboardList').innerHTML = onboardLines(robot).map((l) => `<li class="${l.tone}"><b>${esc(l.label)}</b> ${esc(l.text)}</li>`).join('');
  }

  /** The three places that keep real-robot mapping blocked''')
sub(J, '''    const allowed = allowedActions(session, ctx);
''', '''    renderOnboard(robot, me);
    const allowed = allowedActions(session, ctx);
''')
sub(J, '''  return { allowedActions, ''', '''  return { isOnboard, onboardLines, allowedActions, ''')
A_js = ST / 'app.js'
sub(A_js, '''  manualHost.className = 'card';
''', '''  manualHost.className = 'card';
  manualHost.id = 'manualCard';
''')
X = ST / 'index.html'
sub(X, '<section class="card"><h2>SLAM 맵핑 · SIM ONLY</h2>', '<section class="card" id="slamSimCard"><h2>SLAM 맵핑 · SIM ONLY</h2>')
css = ST / 'style.css'
css.write_text(css.read_text() + '''
/* [D28] 온보드 맵핑 구성: 수동 조종·목표 지정·방문객·운용 모드 화면을 숨긴다(서버·Agent의 거부는 그대로). */
body.onboard-profile :is(#manualCard,#navigationCard,#operatingModeCard,#guideAdminCard,#operationMission,#operationNewMission,#missionCreateCard,#goalDrawer,#goalDrawerBackdrop,#mapSaveCard,#slamSimCard,#gateResetCard,#edgeLinkCard,#systemReadinessCard){display:none !important}
#webMapOnboard ul{padding-left:18px;margin:6px 0}
#webMapOnboard li.bad{color:var(--bad,#c62828)}
#webMapOnboard li.warn{color:var(--warn,#a15c00)}
#webMapESTOP{min-height:48px;width:100%;font-weight:700}
''')

print('applied')
