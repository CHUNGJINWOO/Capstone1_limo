#!/usr/bin/env python3
"""[Claude-06 12-04] 병합 사본에 보강 a~e를 적용한다. 치환 대상이 정확히 한 번이 아니면 중단(손 편집 없이 재현)."""
import pathlib
F = pathlib.Path(__file__).resolve().parents[1] / 'app/fleet_control'
AG = 'agent/limo_robot_agent/limo_robot_agent/'


def sub(rel, old, new):
    p = F / rel
    t = p.read_text()
    if t.count(old) != 1:
        raise SystemExit(f'{rel}: 치환 대상 {t.count(old)}번: {old[:70]!r}')
    p.write_text(t.replace(old, new))


# ---- 서버: 복구 세션, 6단계 표시, 눈 확인 요청 검사
N = 'server/fleet_server/navigation.py'
sub(N, "import base64, json, math, time\n", "import base64, hashlib, json, math, time\n")
sub(N, "RECORD = 'navigation:'\n", """RECORD = 'navigation:'
CHECK_RETRY_S = 10.0             # Agent가 클릭을 받아주는 한도와 같다. 이 시간 안의 같은 세션 재요청은 중복으로 거부한다
EYE_PAIRS = (('UNCONFIRMED_AFTER_INPUT_LOSS', 'OPERATOR_CHECK'), ('CONVERGING', 'UNPROVEN_EYE_CHECK'), ('DEGRADED', 'UNPROVEN_EYE_CHECK'))
""")
sub(N, """        return {'robot_id': robot_id, 'request': rec, 'localization': loc, 'policy': self._nav_policy(robot_id),
                'localized': self._nav_localized(robot_id, rec) if rec else False}""",
    """        return {'robot_id': robot_id, 'request': rec, 'localization': loc, 'policy': self._nav_policy(robot_id),
                'localized': self._nav_localized(robot_id, rec) if rec else False, 'recovery': self._nav_recovery(robot_id, rec)}""")
sub(N, """        c = (self._nav_load(robot_id) or {}).get('pose_check')
        want['pose_check'] = None""", """        c = self._nav_live_check(robot_id)
        want['pose_check'] = None""")
sub(N, "    def _nav_set_pose(", '''    # ------------------------------------------------------------ [Claude-06 12-04] 복구 세션·확인 요청
    def _nav_session(self, robot_id, rec):
        """지금 사람의 확인을 기다리는 '복구 세션' (session_id, 값들). 기다리는 상태가 아니거나 어긋나면 None.
        세션은 관문 boot·무효 회차·지도 요청·지도 버전·초기 위치 seq·stamp 가운데 하나만 바뀌어도 달라진다."""
        r = self.robots.get(robot_id) or {}
        loc = ((r.get('state') or {}).get('localization')) or {}
        inp, pose = loc.get('inputs') or {}, (rec or {}).get('initial_pose') or {}
        if not (rec and r.get('online') and 0 <= time.time() - (r.get('state_ts') or 0) <= 3.0 and inp.get('ok') is True):
            return None
        if not (loc.get('request_id') == rec['request_id'] and loc.get('map_version_id') == rec['map_version_id']
                and type(pose.get('seq')) is int and pose['seq'] == loc.get('initial_pose_seq')
                and (loc.get('status'), loc.get('recovery_need')) in EYE_PAIRS
                and inp.get('boot') and type(inp.get('loc_epoch')) is int and inp.get('pose_stamp')):
            return None
        v = dict(seq=pose['seq'], boot=inp['boot'], loc_epoch=inp['loc_epoch'], stamp=inp['pose_stamp'],
                 request_id=rec['request_id'], map_version_id=rec['map_version_id'])
        sid = hashlib.sha256(json.dumps([robot_id, v], sort_keys=True).encode()).hexdigest()[:20]
        return sid, v

    def _nav_map_problem(self, mvid):
        """지금 이 지도 버전을 근거로 써도 되는가. 문제가 있으면 (코드, 설명)."""
        reg = self.map_registry
        try:
            mv = reg.get_map_version(mvid)
        except Exception:
            return 'map_not_found', 'map version is no longer registered'
        q = mv.get('quarantine') or {}
        if q.get('is_quarantined') or q.get('status') == 'ACTIVE':
            return 'map_quarantined', 'map version is quarantined'
        return None

    def _nav_live_check(self, robot_id):
        """Agent에 넘길 확인 요청. 요청 뒤에 Lease(소유자·회차)·지도 요청·지도 상태가 바뀌었으면 없는 것으로 한다."""
        rec = self._nav_load(robot_id)
        c = (rec or {}).get('pose_check')
        if not isinstance(c, dict):
            return None
        lease = self.lease_view(robot_id)
        if not lease or lease['owner'] != c.get('by') or lease['epoch'] != c.get('lease_epoch'):
            return None
        if c.get('map_version_id') != rec.get('map_version_id') or c.get('request_id') != rec.get('request_id') or self._nav_map_problem(rec['map_version_id']):
            return None
        return c

    def _nav_recovery(self, robot_id, rec):
        """화면용: 서로 다른 여섯 가지를 따로 보여준다. 읽기 전용이며 어떤 허가 판정에도 쓰지 않는다."""
        r = self.robots.get(robot_id) or {}
        state = r.get('state') or {}
        loc = state.get('localization') or {}
        inp = loc.get('inputs') or {}
        fresh = bool(r.get('online')) and 0 <= time.time() - (r.get('state_ts') or 0) <= 3.0
        reasons = inp.get('reasons') if isinstance(inp.get('reasons'), list) else None
        pose = (rec or {}).get('initial_pose') or {}
        got = self._nav_session(robot_id, rec)
        sent = bool(got and (rec.get('pose_check') or {}).get('session_id') == got[0]
                    and time.time() - rec['pose_check'].get('at', 0) <= CHECK_RETRY_S)
        report = state.get('onboard') if isinstance(state.get('onboard'), dict) else {}
        safety = report.get('safety') if isinstance(report.get('safety'), dict) else {}
        lease = self.lease_view(robot_id)

        def stage(key, label, ok, text):
            return {'key': key, 'label': label, 'state': 'unknown' if ok is None else 'ok' if ok else 'wait', 'text': text}
        if not fresh or reasons is None:
            link = stage('link', '구동기·UART 데이터', None, '보고 없음')
        else:
            missing = [x for x in reasons if 'MISSING_OR_STALE' in str(x)]
            link = stage('link', '구동기·UART 데이터', not missing, ('수신 끊김: ' + ', '.join(missing) if missing else '바퀴·IMU 수신 중')
                         + ' (UART 복구 절차 자체는 서버가 알 수 없어 수신 여부로만 판단)')
        sensors = stage('sensor', '새 센서 입력', None if not fresh or 'ok' not in inp else inp.get('ok') is True,
                        '보고 없음' if not fresh or 'ok' not in inp else '정상' if inp.get('ok') is True else '이상 · ' + str(inp.get('reason') or ''))
        confirmed = bool(rec) and self._nav_localized(robot_id, rec)
        match = stage('match', '위치 추정·지도 정합', confirmed if fresh and rec else None,
                      '확정' if confirmed else str(loc.get('status') or '미보고') + (' · ' + str(loc.get('detail')) if loc.get('detail') else ''))
        if got:
            human = stage('human', '사람의 위치·방향 확인', False, '전달함 · 반영 대기' if sent else '필요')
        elif fresh and confirmed and inp.get('localization') == 'VALID':
            human = stage('human', '사람의 위치·방향 확인', True, '지금 필요 없음')
        else:
            human = stage('human', '사람의 위치·방향 확인', None, '아직 확인할 위치가 없음')
        same = bool(rec) and fresh and loc.get('request_id') == rec['request_id'] and loc.get('map_version_id') == rec['map_version_id'] \\
            and (not pose or loc.get('initial_pose_seq') == pose.get('seq'))
        problem = self._nav_map_problem(rec['map_version_id']) if rec else None
        session = stage('session', '지도 버전·복구 세션', None if not rec or not fresh else same and not problem,
                        '지도 미로딩' if not rec else problem[1] if problem else '일치' if same else '서버 요청과 로봇 보고가 다름')
        if not fresh or 'latched' not in safety:
            permit = stage('permit', '안전 잠금·제어 권한', None, '안전 노드 보고 없음')
        else:
            free = safety.get('latched') is False and safety.get('state') == 'NORMAL' and bool(lease)
            permit = stage('permit', '안전 잠금·제어 권한', free,
                           ('안전 잠금 걸림' if safety.get('latched') else '안전 상태 ' + str(safety.get('state')))
                           + (' · 제어권 ' + lease['owner'] if lease else ' · 제어권 없음') + ' (해제와 새 임무는 별도 절차)')
        return {'session_id': got[0] if got and not problem else None, 'request': got[1] if got and not problem else None,
                'sent': sent, 'stages': [link, sensors, match, human, session, permit]}

    def _nav_set_pose(''')
sub('server/fleet_server/service.py', "            'localized': self._nav_localized(robot_id, rec)}\n",
    "            'localized': self._nav_localized(robot_id, rec), 'recovery': self._nav_recovery(robot_id, rec)}\n")   # 화면이 실제로 읽는 로봇 상태
old_check = N
t = (F / N).read_text()
a = t.index("            if action == 'POSE_CHECK':")
b = t.index("            if action == 'UNLOAD':")
(F / N).write_text(t[:a] + """            if action == 'POSE_CHECK':
                # 위치 확인·복구 '요청'일 뿐이다. 안전 잠금 해제(/safety/reset·gate-reset)나 임무 생성은 여기서 하지 않는다.
                self.require_agent_contract(robot_id, 'navigation POSE_CHECK')
                if not rec:
                    raise ApiError(409, 'no_map_loaded', 'load a map first')
                if body.get('map_version_id') != rec['map_version_id']:
                    raise ApiError(409, 'map_version_mismatch', 'this check was made on a different map version')
                problem = self._nav_map_problem(rec['map_version_id'])
                if problem:
                    raise ApiError(409, *problem)
                got = self._nav_session(robot_id, rec)
                if not got:
                    raise ApiError(409, 'nothing_to_check', 'no position is waiting for a check (or the report is stale / inputs unhealthy)')
                sid, v = got
                if body.get('session_id') != sid or any(type(body.get(k)) is not type(v[k]) or body.get(k) != v[k] for k in ('seq', 'boot', 'loc_epoch', 'stamp')):
                    raise ApiError(409, 'recovery_session_changed', 'the shown position belongs to an earlier recovery session; look again')
                integrity = self.map_registry.verify_bundle_integrity(rec['map_version_id'])
                if not integrity.get('ok'):
                    raise ApiError(409, 'map_integrity_failed', f"bundle integrity check failed: {integrity.get('reason')}")
                prev = rec.get('pose_check') or {}
                if prev.get('session_id') == sid and prev.get('lease_epoch') == lease['epoch'] and time.time() - prev.get('at', 0) <= CHECK_RETRY_S:
                    raise ApiError(409, 'duplicate_request', 'this recovery session was already checked; wait for the result')
                rec['pose_check'] = {'id': self._nav_counter('pose_check_seq:' + robot_id), 'seq': v['seq'], 'boot': v['boot'], 'epoch': v['loc_epoch'],
                                     'stamp': v['stamp'], 'request_id': v['request_id'], 'map_version_id': v['map_version_id'], 'session_id': sid,
                                     'by': actor, 'lease_epoch': lease['epoch'], 'at': time.time()}
                self._nav_save(robot_id, rec)
                self.db.event('navigation_pose_checked', f'{actor}: position check / recovery request, session {sid} (initial pose seq {v["seq"]})', robot_id)
                return self.navigation_view(robot_id)
""" + t[b:])

# ---- Agent: 확인 요청의 지도 버전 대조, 관문 사유 전달, 남의/옛 /initialpose 거부 강화
A = AG + 'autoloc_agent.py'
sub(A, """        self.check_done = c.get('id')
        stamp = self.my_stamps.get(self.applied_seq)""", """        self.check_done = c.get('id')
        r = self.request or {}
        if c.get('map_version_id') != r.get('map_version_id') or c.get('request_id') != r.get('request_id'):
            self.verify_note = 'eye check discarded: made for a different map or load request'
            return
        stamp = self.my_stamps.get(self.applied_seq)""")
sub(A, "                    inputs=dict(ok=ok, reason=why, loc_epoch=", "                    inputs=dict(ok=ok, reason=why, reasons=self.gate_field('reasons'), loc_epoch=")
sub(A, """        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        if stamp not in self.my_stamps.values() and self.status""", """        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        q = m.pose.pose
        got = (stamp, q.position.x, q.position.y, q.orientation.z, q.orientation.w)
        cur = self.current_pose
        # 지금 확정하려는 바로 그 위치의 (재)전송만 내 것이다. 옛 stamp의 재생이나 같은 stamp에 다른 값은 남의 것이다.
        mine = cur is not None and got[0] == cur[0] and all(abs(a - b) < 1e-9 for a, b in zip(got[1:], cur[1:]))
        if not mine and self.status""")
sub(A, "        self.my_stamps = {}              # seq -> stamp(ns). 같은 seq의 재전송은 최초 stamp를 유지\n",
    "        self.my_stamps = {}              # seq -> stamp(ns). 같은 seq의 재전송은 최초 stamp를 유지\n        self.current_pose = None         # 마지막으로 내가 보낸 초기 위치 (stamp, x, y, qz, qw)\n")
W = AG + 'localization_worker.py'
sub(W, "        for _ in range(3):\n            self.init_pub.publish(m); time.sleep(.2)",
    "        self.current_pose = (ns, m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w)\n        for _ in range(3):\n            self.init_pub.publish(m); time.sleep(.2)")

# ---- 화면: 운영자 전용, 6단계, 세션에 묶인 요청
P = 'server/fleet_server/static/navigation_panel.js'
t = (F / P).read_text()
a = t.index("  function checkView(robot) {")
b = t.index("  function goalText(r) {")
(F / P).write_text(t[:a] + """  const OPERATOR = me => !!me && ['operator', 'admin'].includes(me.role);

  /** 위치 확인·복구 요청. 서버가 지금의 복구 세션으로 인정한 것만 버튼이 된다. 보낸 값은 화면에 보였던 그 값이다. */
  function checkView(robot, me) {
    const nav = robot && robot.navigation, loc = (robot && robot.state && robot.state.localization) || {};
    const rc = nav && nav.recovery, a = loc.amcl_pose;
    if (!(OPERATOR(me) && rc && rc.session_id && rc.request && !rc.sent && a && loc.initial_pose_seq === rc.request.seq)) return null;
    return { session_id: rc.session_id, map_version_id: rc.request.map_version_id, seq: rc.request.seq, boot: rc.request.boot,
      loc_epoch: rc.request.loc_epoch, stamp: rc.request.stamp,
      label: `위치 확인·복구 요청: 노란 표시 (${a.x.toFixed(1)}, ${a.y.toFixed(1)}) · 방향 ${Math.round(a.yaw * 180 / Math.PI)}° 가 로봇의 실제 위치·방향과 같음` };
  }

  const MARK = { ok: '✔', wait: '…', unknown: '?' };
  function stageView(robot, me) {
    const rc = robot && robot.navigation && robot.navigation.recovery;
    if (!OPERATOR(me) || !rc) return [];                       // 화면의 robot.navigation 은 요약본이라 request 항목이 없다
    return rc.stages.map(s => ({ state: s.state, label: s.label, text: s.text, mark: MARK[s.state] || '?' }));
  }

""" + t[b:])
sub(P, "    return { rows, blocked: steps(robot, me), search: searchView(robot), check: checkView(robot) };",
    "    return { rows, blocked: steps(robot, me), search: searchView(robot), check: checkView(robot, me), stages: stageView(robot, me) };")
sub(P, """        <button type="button" data-nv="eyecheck" hidden></button></div>""", """        <button type="button" data-nv="eyecheck" hidden></button></div>
      <ul class="block-list small recovery-stages" data-nv="stages" aria-label="위치 복구 단계" hidden></ul>""")
sub(P, "      shownCheck = v.check;\n", """      q('stages').hidden = !v.stages.length;
      q('stages').innerHTML = v.stages.map(s => `<li data-state="${esc(s.state)}"><b>${esc(s.mark)} ${esc(s.label)}</b> — ${esc(s.text)}</li>`).join('');
      shownCheck = v.check;
""")
sub(P, "await call(robotPath('/navigation'), { action: 'POSE_CHECK', epoch: r.lease ? r.lease.epoch : null, seq: c.seq, boot: c.boot, loc_epoch: c.loc_epoch, stamp: c.stamp });",
    "await call(robotPath('/navigation'), { action: 'POSE_CHECK', epoch: r.lease ? r.lease.epoch : null, session_id: c.session_id, map_version_id: c.map_version_id,\n        seq: c.seq, boot: c.boot, loc_epoch: c.loc_epoch, stamp: c.stamp });")
sub(P, "result = '눈 확인 전달 — 주행에는 안전 해제와 새 임무가 따로 필요합니다';", "result = '위치 확인·복구 요청 접수 — 로봇이 다시 검사합니다. 잠금 해제나 주행은 아닙니다(안전 해제와 새 임무는 따로)';")
sub(P, "  return { view, steps, goalText, searchView, checkView, mount };", "  return { view, steps, goalText, searchView, checkView, stageView, mount };")
print('OK')
