"""Saved-map navigation (NAVIGATION mode): Map Registry selection -> Agent map_server + AMCL -> goal validation.

One record per robot (meta `navigation:<robot>`):
  {request_id, map_version_id, yaml_sha256, pgm_sha256, verification_status, map_verified, map_meta,
   initial_pose: {x, y, yaw, seq} | None, loaded_by, epoch}
* LOAD needs the current Lease, operating mode NAVIGATION (ACTIVE), a registered, non-quarantined version whose bundle
  passes `verify_bundle_integrity` on disk. UNVERIFIED versions may be loaded (localization tests), but the Safety
  Context then reports map_verified=false and NO mission is admitted; nothing is promoted here.
* INITIAL_POSE must lie on a free cell with footprint clearance on the loaded raster.
* Goals (mission creation and the read-only goal check) are validated on the same raster: inside the map, FREE (not
  OCCUPIED, not UNKNOWN) with GOAL_CLEARANCE_M clearance, and the Agent must report localization CONFIRMED on this
  exact request (map version, request id) before a mission is accepted.
* The record is delivered to the Agent only while NAVIGATION is active (or while a NAVIGATION mission is being
  stopped); leaving NAVIGATION clears it, so re-entering requires a new LOAD and initial pose.
"""
import base64, hashlib, json, math, time

GOAL_CLEARANCE_M = 0.20          # local costmap robot_radius 0.18 m (integrated_nav2_lidar_only_slow_params.yaml) + 2 cm
RECORD = 'navigation:'
CHECK_RETRY_S = 10.0             # Agent가 클릭을 받아주는 한도와 같다. 이 시간 안의 같은 세션 재요청은 중복으로 거부한다
EYE_PAIRS = (('UNCONFIRMED_AFTER_INPUT_LOSS', 'OPERATOR_CHECK'), ('CONVERGING', 'UNPROVEN_EYE_CHECK'), ('DEGRADED', 'UNPROVEN_EYE_CHECK'))


class NavigationMixin:
    def _nav_load(self, robot_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', (RECORD + robot_id,))
        return json.loads(row['v']) if row else None

    def _nav_save(self, robot_id, rec):
        with self.db.transaction():
            if rec is None:
                self.db.x('DELETE FROM meta WHERE k=?', (RECORD + robot_id,))
            else:
                self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (RECORD + robot_id, json.dumps(rec)))

    def navigation_clear(self, robot_id, why):
        if self._nav_load(robot_id) is not None:
            self._nav_save(robot_id, None)
            self.db.event('navigation_cleared', f'saved-map navigation cleared: {why}', robot_id)

    def navigation_view(self, robot_id):
        rec = self._nav_load(robot_id)
        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
        if rec:
            rec = {k: v for k, v in rec.items() if k != 'map_meta'} | {'map_meta': rec.get('map_meta')}
        return {'robot_id': robot_id, 'request': rec, 'localization': loc, 'policy': self._nav_policy(robot_id),
                'localized': self._nav_localized(robot_id, rec) if rec else False, 'recovery': self._nav_recovery(robot_id, rec)}

    def navigation_for_agent(self, robot_id):
        """Desired localization state for the Agent (None outside NAVIGATION or on contract mismatch)."""
        want = self._navigation_for_agent(robot_id)
        if want is None:
            return None
        if self._nav_autoapply(robot_id):
            want = self._navigation_for_agent(robot_id)
        pose = want.get('initial_pose')
        if isinstance(pose, dict):
            want['initial_pose'] = dict(pose, age_s=round(max(0.0, time.time() - (pose.get('at') or 0)), 2))
            if not self._nav_pose_authority(robot_id, pose):
                want['initial_pose'] = None
        c = self._nav_live_check(robot_id)
        want['pose_check'] = None if not isinstance(c, dict) else dict(c, age_s=round(max(0.0, time.time() - (c.get('at') or 0)), 2))
        return want

    def _navigation_for_agent(self, robot_id):
        if not self.agent_contract_ok(robot_id):
            return None
        if self._onboard_nav_profile(robot_id):          # [D28 v5] 온보드 NAV는 운용 모드 없이 항상 NAVIGATION 취급(Agent 프로파일이 배타)
            nav = self._nav_load(robot_id)
            return {k: nav[k] for k in ('request_id', 'map_version_id', 'yaml_sha256', 'pgm_sha256', 'map_verified', 'initial_pose')} if nav else None
        rec = self.mode_view(robot_id, advance=False)
        if rec is None:
            return None
        t = rec.get('transition') or {}
        active = rec['mode'] == 'NAVIGATION' or (rec['mode'] == 'TRANSITIONING' and t.get('from') == 'NAVIGATION'
                                                 and t.get('state') == 'STOPPING_PREVIOUS')
        nav = self._nav_load(robot_id) if active else None
        if not nav:
            return None
        return {k: nav[k] for k in ('request_id', 'map_version_id', 'yaml_sha256', 'pgm_sha256', 'map_verified', 'initial_pose')}

    # ------------------------------------------------------------ [Claude-06 12-03 후보] 자동 초기 위치·후보 선택
    def _nav_search(self, robot_id, rec):
        """Agent가 지금의 지도·요청·복구 세션에 대해 보고한 탐색 결과. 하나라도 어긋나거나 낡으면 None."""
        r = self.robots.get(robot_id) or {}
        loc = ((r.get('state') or {}).get('localization')) or {}
        s, inp = loc.get('autoloc'), loc.get('inputs') or {}
        if not rec or not isinstance(s, dict) or loc.get('status') != 'WAIT_INITIAL_POSE' or not s.get('search_id'):
            return None
        if not r.get('online') or not 0 <= time.time() - (r.get('state_ts') or 0) <= 3.0 or inp.get('ok') is not True:
            return None
        if (s.get('request_id') != rec['request_id'] or s.get('map_version_id') != rec['map_version_id']
                or loc.get('map_version_id') != rec['map_version_id'] or s.get('loc_epoch') != inp.get('loc_epoch')):
            return None
        age = s.get('age_s')
        return s if isinstance(age, (int, float)) and 0 <= age <= 90 else None

    # ------------------------------------------------------------ [Claude-06 12-04] 복구 세션·확인 요청
    def _nav_uart(self, robot_id):
        """(True 정상 | False 비정상 | None 알 수 없음, 보고 원문). 알림이 없는 옛 드라이버는 None이며 정상으로 표시하지 않는다."""
        report = (((self.robots.get(robot_id) or {}).get('state') or {}).get('onboard'))
        u = report.get('uart') if isinstance(report, dict) else None
        if not isinstance(u, dict) or u.get('seen') is not True:
            return None, u if isinstance(u, dict) else None
        return u.get('ok') is True, u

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
        if inp.get('map_ok') is False or self._nav_uart(robot_id)[0] is False:
            return None
        v = dict(seq=pose['seq'], boot=inp['boot'], loc_epoch=inp['loc_epoch'], stamp=inp['pose_stamp'],
                 request_id=rec['request_id'], map_version_id=rec['map_version_id'], map_digest=inp.get('map_digest'),
                 uart_epoch=(self._nav_uart(robot_id)[1] or {}).get('epoch'))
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

    def _nav_pose_authority(self, robot_id, pose):
        """사람이 낸 초기 위치(manual·candidate)를 아직 전달해도 되는가. 이미 적용됐으면 그대로 둔다(알림 재전송용).
        적용 전에 제어권(소유자·회차)이나 서버가 바뀌었으면 전달하지 않는다. 자동 탐색 결과(auto)는 사람의 권한과 무관하다."""
        if (pose.get('source') or 'manual') == 'auto':
            return True
        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
        if loc.get('initial_pose_seq') == pose.get('seq'):
            return True
        lease = self.lease_view(robot_id)
        return bool(lease) and pose.get('server_boot') == self.boot_id and lease['owner'] == pose.get('by') and lease['epoch'] == pose.get('lease_epoch')

    def _nav_live_check(self, robot_id):
        """Agent에 넘길 확인 요청. 요청 뒤에 Lease(소유자·회차)·지도 요청·지도 상태가 바뀌었으면 없는 것으로 한다."""
        rec = self._nav_load(robot_id)
        c = (rec or {}).get('pose_check')
        if not isinstance(c, dict) or c.get('server_boot') != self.boot_id:        # 서버 재시작 전의 요청은 버린다
            return None
        if self._nav_uart(robot_id)[0] is False:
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
            uok, u = self._nav_uart(robot_id)
            drv = ('드라이버 정상(OK)' if uok else '드라이버 이상: %s%s' % (u.get('state'), '' if (u.get('age_s') or 0) <= 1.5 else ' (알림 끊김)')
                   if uok is False else '드라이버 상태 UNKNOWN(알림 없음)')
            data = '수신 끊김: ' + ', '.join(missing) if missing else '바퀴·IMU 수신 중'
            link = stage('link', '구동기·UART 데이터', False if missing or uok is False else (True if uok else None), data + ' · ' + drv)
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
        same = bool(rec) and fresh and loc.get('request_id') == rec['request_id'] and loc.get('map_version_id') == rec['map_version_id'] \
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

    def _nav_set_pose(self, robot_id, rec, actor, x, y, yaw, source, search=None):
        from .service import ApiError
        ok, why, _ = self.check_point(rec, x, y, clearance=0.0)
        if not ok or not math.isfinite(yaw):
            raise ApiError(409, 'pose_invalid', f'initial pose rejected: {why or "yaw"}')
        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
        seq = self._nav_counter('initial_pose_seq:' + robot_id)
        lease = self.lease_view(robot_id)
        rec['initial_pose'] = {'x': x, 'y': y, 'yaw': yaw, 'seq': seq, 'by': actor, 'at': time.time(), 'source': source,
                               'lease_epoch': lease['epoch'] if lease else None, 'server_boot': self.boot_id,
                               'search_id': (search or {}).get('search_id'), 'loc_epoch': (loc.get('inputs') or {}).get('loc_epoch')}
        if search:
            rec['used_search'] = search['search_id']
        rec.pop('pose_check', None)
        self._nav_save(robot_id, rec)
        self.db.event('navigation_initial_pose', f'{actor}: initial pose ({x:.2f}, {y:.2f}, {yaw:.2f}) seq {seq} source {source}', robot_id)

    def _nav_autoapply(self, robot_id):
        """기본 동작: Agent가 '엄격 UNIQUE'를 보고하면 한 번만 초기 위치로 보낸다. 확정은 Agent의 재검증이 한다."""
        from .service import ApiError
        rec = self._nav_load(robot_id)
        s = self._nav_search(robot_id, rec)
        if not s or s.get('status') != 'UNIQUE' or s['search_id'] == rec.get('used_search') or len(s.get('candidates') or []) != 1 or s['age_s'] > 15:
            return False
        key = '%s:%s' % (s.get('loc_epoch'), rec['request_id'])
        tries = rec.get('auto_tries') or {}
        if tries.get(key, 0) >= 3:                       # 자동 시도가 거듭 확정에 실패하면 멈추고 운용자에게 맡긴다
            return False
        rec['auto_tries'] = {key: tries.get(key, 0) + 1}
        c = s['candidates'][0]
        try:
            self._nav_set_pose(robot_id, rec, 'autoloc', float(c['x']), float(c['y']), float(c['yaw']), 'auto', s)
        except (ApiError, KeyError, TypeError, ValueError):
            rec['used_search'] = s['search_id']; self._nav_save(robot_id, rec)
            return False
        return True

    def _nav_localized(self, robot_id, rec):
        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
        pose = rec.get('initial_pose') or {}
        return (loc.get('status') == 'CONFIRMED' and loc.get('request_id') == rec['request_id']
                and loc.get('map_version_id') == rec['map_version_id'] and loc.get('initial_pose_seq') == pose.get('seq'))

    # ------------------------------------------------------------ raster
    def _nav_raster(self, rec):
        cache = getattr(self, '_nav_raster_cache', None)
        if cache and cache[0] == (rec['map_version_id'], rec['pgm_sha256']):
            return cache[1]
        from .map_registry import parse_pgm_p5, parse_ros_map_yaml
        reg = self.map_registry
        meta = parse_ros_map_yaml(reg.read_bundle_file(rec['map_version_id'], 'map.yaml'))
        pgm = parse_pgm_p5(reg.read_bundle_file(rec['map_version_id'], 'map.pgm'))
        raster = {'w': pgm['width'], 'h': pgm['height'], 'canon': pgm['canonical_bytes'], 'res': float(meta['resolution']),
                  'origin': [float(v) for v in meta['origin']]}
        self._nav_raster_cache = ((rec['map_version_id'], rec['pgm_sha256']), raster)
        return raster

    def check_point(self, rec, x, y, clearance=GOAL_CLEARANCE_M):
        """(ok, reason, detail) for a map-frame point on the loaded raster (canonical FREE/OCCUPIED/UNKNOWN cells)."""
        from .map_registry import CANON_FREE, CANON_OCCUPIED
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in (x, y)):
            return False, 'NOT_FINITE', {}
        r = self._nav_raster(rec)
        ox, oy, oyaw = r['origin'][0], r['origin'][1], (r['origin'][2] if len(r['origin']) > 2 else 0.0)
        dx, dy = x - ox, y - oy
        lx, ly = math.cos(oyaw) * dx + math.sin(oyaw) * dy, -math.sin(oyaw) * dx + math.cos(oyaw) * dy
        cf, rf = lx / r['res'], ly / r['res']
        if not (0 <= cf < r['w'] and 0 <= rf < r['h']):
            return False, 'OUTSIDE_MAP', {}
        col, row = int(math.floor(cf)), r['h'] - 1 - int(math.floor(rf))
        center = r['canon'][row * r['w'] + col]
        detail = {'cell': [col, row]}
        if center == CANON_OCCUPIED:
            return False, 'OCCUPIED', detail
        if center != CANON_FREE:
            return False, 'UNKNOWN_AREA', detail
        n = int(math.ceil(clearance / r['res']))
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if (dr * dr + dc * dc) * r['res'] ** 2 > clearance ** 2:
                    continue
                rr, cc = row + dr, col + dc
                if not (0 <= rr < r['h'] and 0 <= cc < r['w']):
                    return False, 'FOOTPRINT_OUTSIDE_MAP', detail
                v = r['canon'][rr * r['w'] + cc]
                if v != CANON_FREE:
                    return False, 'FOOTPRINT_OCCUPIED' if v == CANON_OCCUPIED else 'FOOTPRINT_UNKNOWN', dict(detail, blocked_cell=[cc, rr])
        return True, None, detail

    def goal_check(self, robot_id, x, y):
        rec = self._nav_load(robot_id)
        if not rec:
            return {'ok': False, 'reason': 'NO_MAP_LOADED'}
        ok, why, d = self.check_point(rec, x, y)
        return {'ok': ok, 'reason': why, 'map_version_id': rec['map_version_id'], 'localized': self._nav_localized(robot_id, rec),
                'clearance_m': GOAL_CLEARANCE_M, **d}

    def require_valid_goal(self, robot_id, x, y):
        """Mission admission on a saved map: localization confirmed on this request and a valid goal cell."""
        from .service import ApiError
        rec = self._nav_load(robot_id)
        if rec is None and self._onboard_nav_profile(robot_id):
            raise ApiError(409, 'no_map_loaded', 'load a registered map and set the initial pose first')
        if rec is None:
            if self.mode_view(robot_id, advance=False) is not None:
                raise ApiError(409, 'no_map_loaded', 'load a registered map and set the initial pose first')
            return
        if not self._nav_localized(robot_id, rec):
            raise ApiError(409, 'localization_not_confirmed', 'localization on the loaded map is not CONFIRMED')
        ok, why, _ = self.check_point(rec, x, y)
        if not ok:
            raise ApiError(409, 'goal_invalid', f'goal rejected on {rec["map_version_id"]}: {why}')

    # ------------------------------------------------------------ operator requests
    def request_navigation(self, robot_id, actor, body):
        from .service import ApiError
        if not isinstance(body, dict):
            raise ApiError(400, 'bad_request', 'JSON object required')
        with self.lock:
            if robot_id not in self.robots:
                raise ApiError(404, 'unknown_robot', 'robot not registered')
            lease = self.lease_view(robot_id)
            if not lease or lease['owner'] != actor or type(body.get('epoch')) is not int or lease['epoch'] != body['epoch']:
                raise ApiError(409, 'lease_required', 'current owner and epoch required')
            self.require_mode(robot_id, 'NAVIGATION', 'mode_not_navigation')
            if (self.robots[robot_id].get('agent') or {}).get('navigation_localization') is not True:
                raise ApiError(409, 'localization_unavailable', 'agent has no saved-map localization worker')
            if (self.robots[robot_id].get('agent') or {}).get('navigation_profile') and not self._onboard_nav_profile(robot_id):
                raise ApiError(409, 'navigation_not_enabled', 'this server was started without --onboard-navigation (or the agent is not a real NAV agent)')
            action = body.get('action')
            rec = self._nav_load(robot_id)
            if action == 'LOAD':
                self.require_agent_contract(robot_id, 'navigation LOAD')
                return self._nav_request_load(robot_id, actor, body, lease)
            if action in ('INITIAL_POSE', 'INITIAL_POSE_CANDIDATE'):
                self.require_agent_contract(robot_id, 'navigation INITIAL_POSE')
                if not rec:
                    raise ApiError(409, 'no_map_loaded', 'load a map first')
                loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
                # [12-04 통합] 입력 상태(inputs)를 보고하는 Agent(자동 위치 추정 후보)만 이 검사로 미리 거부한다. 12-03 실차 배포
                # Agent(nav_1202_2115)는 이 항목 자체를 보내지 않아, 그대로 두면 모든 초기 위치가 거부됐다(격리 종단에서 재현).
                # 학습 메모: '항목이 없다'(옛 Agent, 기존 동작 유지)와 '항목이 있는데 정상이 아니다'(거부)는 다르다. 후보·눈 확인
                # 경로(INITIAL_POSE_CANDIDATE, POSE_CHECK)는 inputs 보고가 있어야만 열리므로 옛 Agent 에는 열리지 않는다.
                if 'inputs' in loc and (loc.get('inputs') or {}).get('ok') is not True:
                    raise ApiError(409, 'inputs_not_healthy', 'sensor input is not healthy; a position given now would be discarded')
                if action == 'INITIAL_POSE':
                    try:
                        x, y, yaw = (float(body[k]) for k in ('x', 'y', 'yaw'))
                    except (KeyError, TypeError, ValueError):
                        raise ApiError(400, 'bad_pose', 'numeric x, y, yaw required')
                    self._nav_set_pose(robot_id, rec, actor, x, y, yaw, 'manual')
                    return self.navigation_view(robot_id)
                s = self._nav_search(robot_id, rec)
                if not s or s.get('status') != 'SELECT' or s['search_id'] != body.get('search_id') or s['search_id'] == rec.get('used_search'):
                    raise ApiError(409, 'candidates_not_current', 'the candidate list changed or expired; look at the new one')
                hit = [c for c in s.get('candidates') or [] if c.get('id') == body.get('candidate_id') and type(body.get('candidate_id')) is int]
                if len(hit) != 1:
                    raise ApiError(409, 'candidate_unknown', 'no such candidate in the current list')
                c = hit[0]
                self._nav_set_pose(robot_id, rec, actor, float(c['x']), float(c['y']), float(c['yaw']), 'candidate', s)
                return self.navigation_view(robot_id)
            if action == 'POSE_CHECK':
                # 위치 확인·복구 '요청'일 뿐이다. 안전 잠금 해제(/safety/reset·gate-reset)나 임무 생성은 여기서 하지 않는다.
                self.require_agent_contract(robot_id, 'navigation POSE_CHECK')
                if not rec:
                    raise ApiError(409, 'no_map_loaded', 'load a map first')
                if body.get('map_version_id') != rec['map_version_id']:
                    raise ApiError(409, 'map_version_mismatch', 'this check was made on a different map version')
                problem = self._nav_map_problem(rec['map_version_id'])
                if problem:
                    raise ApiError(409, *problem)
                if self._nav_uart(robot_id)[0] is False:
                    raise ApiError(409, 'driver_not_ready', 'motor driver (UART) is not ready; recover it first')
                if (((self.robots[robot_id].get('state') or {}).get('localization') or {}).get('inputs') or {}).get('map_ok') is False:
                    raise ApiError(409, 'robot_map_mismatch', 'the robot is publishing a different map from the one it loaded')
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
                                     'by': actor, 'lease_epoch': lease['epoch'], 'server_boot': self.boot_id, 'at': time.time()}
                self._nav_save(robot_id, rec)
                self.db.event('navigation_pose_checked', f'{actor}: position check / recovery request, session {sid} (initial pose seq {v["seq"]})', robot_id)
                return self.navigation_view(robot_id)
            if action == 'UNLOAD':
                self.navigation_clear(robot_id, f'unloaded by {actor}')
                return self.navigation_view(robot_id)
            raise ApiError(400, 'bad_action', 'action must be LOAD, INITIAL_POSE, INITIAL_POSE_CANDIDATE, POSE_CHECK or UNLOAD')

    def _nav_counter(self, key):
        row = self.db.one('SELECT v FROM meta WHERE k=?', (key,))
        n = (int(row['v']) if row else 0) + 1
        self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (key, str(n)))
        return n

    def _nav_request_load(self, robot_id, actor, body, lease):
        from .service import ApiError
        reg = self.map_registry
        mvid = body.get('map_version_id')
        if reg is None or not isinstance(mvid, str):
            raise ApiError(400, 'map_version_required', 'map_version_id of a registered map is required')
        try:
            mv = reg.get_map_version(mvid)
        except Exception:
            raise ApiError(404, 'map_not_found', 'map version is not registered')
        expected = body.get('expected_content_sha256')
        if expected is not None and expected != mv.get('content_sha256') and expected != (mv.get('sha256') or {}).get('content_sha256'):
            raise ApiError(409, 'map_version_mismatch', 'the registered version differs from the one shown to the operator')
        if (mv.get('quarantine') or {}).get('is_quarantined') or (mv.get('quarantine') or {}).get('status') == 'ACTIVE':
            raise ApiError(409, 'map_quarantined', 'map version is quarantined')
        integrity = reg.verify_bundle_integrity(mvid)
        if not integrity.get('ok'):
            self.db.event('navigation_load_refused', f'{mvid}: bundle integrity failed', robot_id, level='warning', data=integrity)
            raise ApiError(409, 'map_integrity_failed', f"bundle integrity check failed: {integrity.get('reason')}")
        sha = mv.get('sha256') or {}
        status = mv.get('verification_status')
        rec = {'request_id': self._nav_counter('navigation_request_seq:' + robot_id), 'map_version_id': mvid,
               'yaml_sha256': sha.get('yaml_sha256') or mv.get('yaml_sha256'), 'pgm_sha256': sha.get('pgm_sha256') or mv.get('pgm_sha256'),
               'verification_status': status, 'map_verified': status == 'VERIFIED', 'initial_pose': None,
               'loaded_by': actor, 'epoch': lease['epoch'], 'at': time.time()}
        if not rec['yaml_sha256'] or not rec['pgm_sha256']:
            raise ApiError(409, 'map_integrity_failed', 'registry record lacks file checksums')
        try:
            raster = self._nav_raster(rec)
        except Exception as exc:
            raise ApiError(409, 'map_integrity_failed', f'map files unreadable: {type(exc).__name__}')
        rec['map_meta'] = {'width': raster['w'], 'height': raster['h'], 'resolution': raster['res'], 'origin': raster['origin']}
        self._nav_save(robot_id, rec)
        self.db.event('navigation_load', f'{actor}: load {mvid} ({status}) request {rec["request_id"]}', robot_id)
        return self.navigation_view(robot_id)

    def agent_map_bundle(self, robot_id, boot, body):
        """Agent download of the CURRENTLY requested map version only (checksums verified by the Registry on read)."""
        from .service import ApiError
        with self.lock:
            self.check_session(robot_id, boot)
            want = self.navigation_for_agent(robot_id)
            if not want or body.get('map_version_id') != want['map_version_id'] or body.get('file') not in ('map.yaml', 'map.pgm'):
                raise ApiError(409, 'not_requested', 'only the requested map version may be downloaded')
            data = self.map_registry.read_bundle_file(want['map_version_id'], body['file'])
            return {'map_version_id': want['map_version_id'], 'file': body['file'], 'data_b64': base64.b64encode(data).decode('ascii')}
