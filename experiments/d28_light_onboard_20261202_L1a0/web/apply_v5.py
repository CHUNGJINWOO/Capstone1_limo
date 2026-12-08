#!/usr/bin/env python3
"""[D28 v5] v4에 온보드 지도 기반 자율주행(NAV) 프로파일을 더한다. 사용: apply_v5.py <v4를 복사한 폴더>
Agent 프로파일 onboard_navigation(= 기존 LocalizationWorker + 온보드 임무 확인), 서버 admission(옛 Safety Gate 문맥 대신 온보드 문맥), 웹 연결."""
import sys
from pathlib import Path
root = Path(sys.argv[1]); PARTS = Path(__file__).resolve().parent / 'v5_parts'
A = root / 'agent/limo_robot_agent/limo_robot_agent'
S = root / 'server/fleet_server'


def sub(path, old, new, n=1):
    s = path.read_text()
    assert s.count(old) == n, (path.name, old[:70], s.count(old))
    path.write_text(s.replace(old, new))


# ================================================================ Agent
(A / 'onboard_nav.py').write_text((PARTS / 'onboard_nav.py').read_text())
R = A / 'ros_adapter.py'
sub(R, "from .pngmap import grid_png, grid_stats\n", "from .pngmap import grid_png, grid_stats\nfrom . import onboard_nav\n")
sub(R, "    onboard = False\n", "    onboard = False\n    onboard_nav_enabled = False          # [D28 v5] 지도 기반 자율주행 프로파일\n")
sub(R, "        self._facts, self._plan_raw, self._plan_decoded = None, None, None\n",
    "        self._facts, self._plan_raw, self._plan_decoded = None, None, None\n        self.onboard_safety_epoch, self._safety_was_bad, self.onboard_safety_boot = 0, True, self.agent_boot_id + '-ls'\n")
sub(R, "                motor = self.onboard_motor()\n", "                self._track_safety_epoch()\n                motor = self.onboard_motor()\n")
sub(R, "    def onboard_motor(self):\n", (PARTS / 'ros_nav_methods.txt').read_text() + "    def onboard_motor(self):\n")
sub(R, "'graph_facts': self.onboard_facts_info()}\n", "'graph_facts': self.onboard_facts_info(), 'safety_epoch': self.onboard_safety_epoch,\n                'safety_boot': self.onboard_safety_boot, 'navigation': self.onboard_nav_enabled}\n")
sub(R, "    def _verify_nav_preconditions(self, cmd):\n", "    def _verify_nav_preconditions(self, cmd):\n        if self.onboard_nav_enabled:             # [D28 v5] 온보드 NAV: 옛 Gate 증거 대신 위치 확인·light_safety·모터 경로 판정\n            return onboard_nav.verify(self, cmd)\n")
sub(R, "                fault = check_active_goal_safety(\n", "                fault = onboard_nav.goal_fault(self, a) if self.onboard_nav_enabled else check_active_goal_safety(\n")

N = A / 'agent_node.py'
sub(N, "    tmp.declare_parameter('onboard_allow_motion', False)", "    tmp.declare_parameter('onboard_navigation', False)       # [D28 v5] 저장 지도 자율주행(웹에서 지도 선택 → map_server+AMCL을 Agent가 소유). onboard_mapping과 배타\n    tmp.declare_parameter('onboard_allow_motion', False)")
sub(N, "    if onboard_allow_motion and not onboard_mapping:\n        sys.exit('onboard_allow_motion requires onboard_mapping')\n",
    "    onboard_navigation = g('onboard_navigation') is True\n    if onboard_allow_motion and not (onboard_mapping or onboard_navigation):\n        sys.exit('onboard_allow_motion requires onboard_mapping or onboard_navigation')\n")
sub(N, "    map_save_enabled = bool(g('map_save_enabled'))\n", """    if onboard_navigation and (onboard_mapping or onboard_slam_respawn or mode != 'real' or sim or allow or web_mapping_enabled or slam_sim_enabled
                               or manual_enabled or auto_enabled or web_bench_enabled or locked_arbiter or bool(g('map_save_enabled'))
                               or real_locked_requested or recording_enabled or nav_loc_enabled
                               or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0')):
        # [D28 v5] 맵핑과 NAV는 한 번에 하나(Agent 인자가 배타). 수동·기록·다른 맵핑·SIM은 켤 수 없고 ROS는 로봇 안에만 있어야 한다.
        sys.exit('onboard_navigation requires a real Agent, is exclusive with onboard_mapping, and needs ROS_LOCALHOST_ONLY=1 and a non-zero ROS_DOMAIN_ID')
    if onboard_navigation:
        nav_loc_enabled = True                   # 저장 지도 localization 작업기를 쓴다(온보드 NAV에서만 실차 허용)
    allow_eff = allow or onboard_navigation      # 임무 실행기는 켜지되 옛 Gate 증거 대신 onboard_nav 확인을 쓴다
    map_save_enabled = bool(g('map_save_enabled'))
""")
sub(N, "        allow_missions=allow,\n", "        allow_missions=allow_eff,\n")
sub(N, "'missions_enabled': allow,", "'missions_enabled': allow_eff,")
sub(N, "    if onboard_mapping:                                      # executor가 돌기 전에 구독·발행·클라이언트를 만든다\n        robot.enable_onboard(allow_motion=onboard_allow_motion, slam_respawn=onboard_slam_respawn)\n",
    "    if onboard_mapping or onboard_navigation:                # executor가 돌기 전에 구독·발행·클라이언트를 만든다\n        robot.enable_onboard(allow_motion=onboard_allow_motion, slam_respawn=onboard_slam_respawn)\n    if onboard_navigation:\n        robot.enable_onboard_nav()\n")
sub(N, "if onboard_mapping else {}), ", "if onboard_mapping else {}), **({'navigation_profile': 'onboard_nav', 'onboard_allow_motion': onboard_allow_motion} if onboard_navigation else {}), ")
sub(N, "        locw = LocalizationWorker(robot, agent, sdir)\n", "        locw = LocalizationWorker(robot, agent, sdir)\n        if onboard_navigation:\n            robot.onboard_loc = locw\n")

# ================================================================ 서버
M = S / '__main__.py'
sub(M, "    onboard_allow_motion: bool = False ", "    onboard_navigation: bool = False       # [D28 v5] 온보드 지도 기반 자율주행(NAV) 프로파일을 받는다(기본 꺼짐)\n    onboard_nav_unverified: bool = False   # [D28 v5] UNVERIFIED 등록 지도로도 NAV 임무를 허가한다(사용자 결정 필요, 기본 꺼짐)\n    onboard_allow_motion: bool = False ")
sub(M, "    s.add_argument('--onboard-allow-motion'", "    s.add_argument('--onboard-navigation', action='store_true', help='D28: accept the onboard saved-map navigation profile (missions only while localization is CONFIRMED)')\n    s.add_argument('--onboard-navigation-unverified-maps', action='store_true', help='D28: allow NAV missions on UNVERIFIED registered maps (policy decision; default off)')\n    s.add_argument('--onboard-allow-motion'")
sub(M, "    if a.onboard_allow_motion and not a.onboard_locked_mapping:\n        sys.exit('--onboard-allow-motion requires --onboard-locked-mapping')\n",
    "    if a.onboard_navigation and a.require_operating_mode:\n        sys.exit('--onboard-navigation cannot be combined with --require-operating-mode (this profile has no operating-mode selector)')\n"
    "    if a.onboard_navigation and a.onboard_locked_mapping:\n        sys.exit('--onboard-navigation and --onboard-locked-mapping are mutually exclusive (one onboard profile per server run)')\n"
    "    if a.onboard_navigation_unverified_maps and not a.onboard_navigation:\n        sys.exit('--onboard-navigation-unverified-maps requires --onboard-navigation')\n"
    "    if a.onboard_allow_motion and not (a.onboard_locked_mapping or a.onboard_navigation):\n        sys.exit('--onboard-allow-motion requires --onboard-locked-mapping or --onboard-navigation')\n")
sub(M, "onboard_allow_motion=a.onboard_allow_motion,", "onboard_allow_motion=a.onboard_allow_motion, onboard_navigation=a.onboard_navigation, onboard_nav_unverified=a.onboard_navigation_unverified_maps,")
P = S / 'mapping.py'
sub(P, "    def _onboard_profile(self, robot_id):\n", (PARTS / 'server_nav.txt').read_text() + "    def _onboard_profile(self, robot_id):\n")
sub(S / 'safety.py', "    def safety_context(self, robot_id, *, operator_terminal_review=False, active_continuation=False):\n",
    "    def safety_context(self, robot_id, *, operator_terminal_review=False, active_continuation=False):\n        if self._onboard_nav_profile(robot_id):          # [D28 v5] 옛 Safety Gate 문맥 대신 온보드 문맥(위치 확인·light_safety·모터 경로)\n            return self.onboard_nav_context(robot_id)\n")
sub(S / 'readiness.py', "        if not self._supervisor_required(self.robots.get(robot_id)):\n            return                     # explicitly simulated mock robot",
    """        if what == 'mission' and self._onboard_nav_profile(robot_id):
            # [D28 v5] 온보드 NAV: supervisor·Motion Watchdog·옛 Gate 대신 새 상태(≤3 s)에서 안전 계층·모터 경로·LiDAR를 엄격히 본다
            r = self.robots.get(robot_id) or {}
            problem = ('RECONCILIATION_REQUIRED' if r.get('reconciliation_required') or not r.get('reconciled') else self.onboard_motion_problem(robot_id))
            if problem:
                raise ApiError(409, 'robot_not_ready', f'{what} refused: {problem}')
            return
        if not self._supervisor_required(self.robots.get(robot_id)):
            return                     # explicitly simulated mock robot""")
Nv = S / 'navigation.py'
sub(Nv, "        rec = self.mode_view(robot_id, advance=False)\n        if rec is None:\n            return None\n",
    "        if self._onboard_nav_profile(robot_id):          # [D28 v5] 온보드 NAV는 운용 모드 없이 항상 NAVIGATION 취급(Agent 프로파일이 배타)\n            nav = self._nav_load(robot_id)\n            return {k: nav[k] for k in ('request_id', 'map_version_id', 'yaml_sha256', 'pgm_sha256', 'map_verified', 'initial_pose')} if nav else None\n"
    "        rec = self.mode_view(robot_id, advance=False)\n        if rec is None:\n            return None\n")
sub(Nv, "        if rec is None:\n            if self.mode_view(robot_id, advance=False) is not None:",
    "        if rec is None and self._onboard_nav_profile(robot_id):\n            raise ApiError(409, 'no_map_loaded', 'load a registered map and set the initial pose first')\n        if rec is None:\n            if self.mode_view(robot_id, advance=False) is not None:")
sub(S / 'service.py', "'navigation': self._nav_summary(r['robot_id']),", "'navigation': self._nav_summary(r['robot_id']), 'navigation_policy': self._nav_policy(r['robot_id']),")
sub(S / 'service.py', "raise ApiError(409, 'safety_not_ready', 'fresh verified safety context and idle Nav2 required')",
    "raise ApiError(409, 'safety_not_ready', 'fresh verified safety context and idle Nav2 required' + (lambda why: f' ({why})' if why else '')(((getattr(self, 'safety_context_reasons', {}) or {}).get(robot_id) or {}).get('reason')))")
sub(Nv, "        return {'robot_id': robot_id, 'request': rec, 'localization': loc,", "        return {'robot_id': robot_id, 'request': rec, 'localization': loc, 'policy': self._nav_policy(robot_id),")
sub(Nv, "                raise ApiError(409, 'localization_unavailable', 'agent has no saved-map localization worker')\n",
    "                raise ApiError(409, 'localization_unavailable', 'agent has no saved-map localization worker')\n"
    "            if (self.robots[robot_id].get('agent') or {}).get('navigation_profile') and not self._onboard_nav_profile(robot_id):\n"
    "                raise ApiError(409, 'navigation_not_enabled', 'this server was started without --onboard-navigation (or the agent is not a real NAV agent)')\n")
sub(S / 'operating_mode.py', "'onboard mapping profile has no operating-mode selector; use mapping START'", "'onboard profile has no operating-mode selector (mapping: use START; navigation: load a map)'")
sub(S / 'operating_mode.py', "            if self._onboard_profile(robot_id):\n", "            if self._onboard_profile(robot_id) or self._onboard_nav_profile(robot_id):\n")

# ================================================================ 화면
J = S / 'static'
sub(J / 'navigation_panel.js', "    else if (!om || om.mode !== 'NAVIGATION' || (om.transition && om.transition.state !== 'ACTIVE' && om.transition.state !== 'FAILED'))",
    "    else if (!onboardNav && (!om || om.mode !== 'NAVIGATION' || (om.transition && om.transition.state !== 'ACTIVE' && om.transition.state !== 'FAILED')))")
sub(J / 'navigation_panel.js', "    const out = { load: '', pose: '', goal: '' };\n", "    const out = { load: '', pose: '', goal: '' };\n    const onboardNav = !!(robot && robot.agent && robot.agent.navigation_profile === 'onboard_nav');   // 온보드 NAV는 운용 모드 전환 없이 쓴다\n")
sub(J / 'navigation_panel.js', "    function render() {\n      const robot = opts.getRobot(), me = opts.getMe(); const v = view(robot, me);\n",
    "    function render() {\n      const robot = opts.getRobot(), me = opts.getMe(); const v = view(robot, me);\n      if (typeof document !== 'undefined' && document.body) document.body.classList.toggle('onboard-nav-profile', !!(robot && robot.agent && robot.agent.navigation_profile === 'onboard_nav'));\n")
sub(J / 'map_view.js', "function onboardLive(robot) { return !!(robot && robot.agent && robot.agent.mapping_profile === 'onboard'); }",
    "function onboardLive(robot) { return !!(robot && robot.agent && (robot.agent.mapping_profile === 'onboard' || robot.agent.navigation_profile === 'onboard_nav')); }")
sub(J / 'navigation_panel.js', "(nav.map_verified ? '' : 'UNVERIFIED 지도 · 임무 불가'));", "(nav.map_verified || (robot.navigation_policy && robot.navigation_policy.unverified_maps_allowed) ? '' : 'UNVERIFIED 지도 · 임무 불가'));")
sub(J / 'navigation_panel.js', "      <p class=\"small\" data-nv=\"result\" role=\"status\"></p>", "      <p class=\"small bad\" data-nv=\"policy\" role=\"alert\"></p><p class=\"small\" data-nv=\"result\" role=\"status\"></p>")
sub(J / 'navigation_panel.js', "      q('error').textContent = error; q('result').textContent = result;", "      q('error').textContent = error; q('result').textContent = result;\n      q('policy').textContent = (robot && robot.navigation_policy && robot.navigation_policy.unverified_maps_allowed) ? '⚠ UNVERIFIED 지도 시험 허용 중 (서버 시작 옵션). 시험이 끝나면 옵션 없이 서버를 다시 띄우세요. 지도 검증 상태는 UNVERIFIED 그대로입니다.' : '';")
css = J / 'style.css'
css.write_text(css.read_text() + """
/* [D28 v5] 온보드 지도 기반 자율주행 프로파일: 맵핑·운용 모드·수동 조종 화면을 숨기고 저장 지도 자율주행·임무·취소 화면만 둔다. */
body.onboard-nav-profile :is(#webMapCard,#mapSaveCard,#slamSimCard,#operatingModeCard,#gateResetCard,#edgeLinkCard,#manualCard,#systemReadinessCard,#guideAdminCard){display:none !important}
""")
print('applied v5')
