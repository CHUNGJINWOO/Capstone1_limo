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
import base64, json, math, time

GOAL_CLEARANCE_M = 0.20          # local costmap robot_radius 0.18 m (integrated_nav2_lidar_only_slow_params.yaml) + 2 cm
RECORD = 'navigation:'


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
                'localized': self._nav_localized(robot_id, rec) if rec else False}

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
        c = (self._nav_load(robot_id) or {}).get('pose_check')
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

    def _nav_set_pose(self, robot_id, rec, actor, x, y, yaw, source, search=None):
        from .service import ApiError
        ok, why, _ = self.check_point(rec, x, y, clearance=0.0)
        if not ok or not math.isfinite(yaw):
            raise ApiError(409, 'pose_invalid', f'initial pose rejected: {why or "yaw"}')
        loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
        seq = self._nav_counter('initial_pose_seq:' + robot_id)
        rec['initial_pose'] = {'x': x, 'y': y, 'yaw': yaw, 'seq': seq, 'by': actor, 'at': time.time(), 'source': source,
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
                if (loc.get('inputs') or {}).get('ok') is not True:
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
                pose = (rec or {}).get('initial_pose') or {}
                loc = (((self.robots.get(robot_id) or {}).get('state') or {}).get('localization')) or {}
                inp = loc.get('inputs') or {}
                fresh = 0 <= time.time() - ((self.robots.get(robot_id) or {}).get('state_ts') or 0) <= 3.0
                if not (rec and fresh and type(body.get('seq')) is int and body['seq'] == pose.get('seq') == loc.get('initial_pose_seq')
                        and loc.get('request_id') == rec['request_id']
                        and (loc.get('status'), loc.get('recovery_need')) in (('UNCONFIRMED_AFTER_INPUT_LOSS', 'OPERATOR_CHECK'), ('CONVERGING', 'AMBIGUOUS_EYE_CHECK'),
                                                                              ('DEGRADED', 'AMBIGUOUS_EYE_CHECK'))
                        and body.get('boot') == inp.get('boot') and body.get('loc_epoch') == inp.get('loc_epoch') and body.get('stamp') == inp.get('pose_stamp') and inp.get('pose_stamp')):
                    raise ApiError(409, 'nothing_to_check', 'the shown position is not the one waiting for an eye check')
                rec['pose_check'] = {'id': self._nav_counter('pose_check_seq:' + robot_id), 'seq': pose['seq'], 'boot': body['boot'], 'epoch': body['loc_epoch'],
                                     'stamp': body['stamp'], 'by': actor, 'at': time.time()}
                self._nav_save(robot_id, rec)
                self.db.event('navigation_pose_checked', f'{actor}: eye check of initial pose seq {pose["seq"]}', robot_id)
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
