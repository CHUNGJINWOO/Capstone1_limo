"""[Claude-06 12-04] 위치 확인·복구 '요청'의 거부 시험(합성 자료, 루프백, ROS 그래프 없음).

모든 거부 시험은 같은 구성에서 허용되는 양성 대조를 함께 둔다. 사용: run_unit.sh 참고(CAPSTONE45_SNAPSHOT = 병합 사본)."""
import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace

T = Path(os.environ['CAPSTONE45_SNAPSHOT']) / 'fleet_control'
sys.path[:0] = [str(T / 'tests'), str(T / 'server'), str(T / 'tools'), str(T / 'agent' / 'limo_robot_agent')]

import test_phase5_guide as base                      # noqa: E402
import test_visitor_gateway as gwt                    # noqa: E402
import visitor_gateway                                # noqa: E402
from fleet_server.auth import Auth, Principal, init_tokens   # noqa: E402
from fleet_server.http_api import Servers             # noqa: E402
from fleet_server.service import ApiError             # noqa: E402

OPER, ADMIN = base.OPER, base.ADMIN


class Recovery(unittest.TestCase):
    navigate = base.Guide.navigate
    def setUp(self):
        base.Guide.setUp(self)
        cfg = SimpleNamespace(**vars(base.CFG))
        cfg.require_operating_mode = False
        cfg.onboard_navigation = True
        cfg.onboard_allow_motion = False
        cfg.onboard_nav_unverified = False
        self.f.cfg = cfg
        self.db.x("DELETE FROM meta WHERE k LIKE '%mode%' AND k LIKE '%:R'")      # 온보드 NAV는 운용 모드 기록 없이 돈다
        assert self.f.mode_view('R', advance=False) is None
        self.f.robots['R']['agent'].update(navigation_profile='onboard_nav', mode='real', simulated=False, navigation_localization=True)
        self.mvid = self.mv['map_version_id']
        sha = self.mv.get('sha256') or {}
        self.f._nav_save('R', {'request_id': 7, 'map_version_id': self.mvid, 'yaml_sha256': sha.get('yaml_sha256') or self.mv.get('yaml_sha256'),
                               'pgm_sha256': sha.get('pgm_sha256') or self.mv.get('pgm_sha256'), 'map_verified': True,
                               'initial_pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'seq': 3, 'at': time.time()}})
        self.report()
        root = Path(tempfile.mkdtemp(dir=self.tmp))
        init_tokens(str(root), str(root / 'sec'), ['R'])
        self.tok = {n: (root / 'sec' / (n + '.token')).read_text().strip() for n in ('admin', 'operator', 'viewer', 'agent-R')}
        self.srv = Servers(self.f, Auth(str(root)), ['127.0.0.1'], 0, map_registry=self.reg)
        self.f.housekeeping = lambda: None
        self.port = self.srv.srvs[0].server_address[1]
        self.thread = threading.Thread(target=self.srv.serve_forever, daemon=True); self.thread.start()
        self.gw = visitor_gateway.serve(0, self.port)
        threading.Thread(target=self.gw.serve_forever, daemon=True).start()

    def tearDown(self):
        self.gw.shutdown(); self.gw.server_close()
        self.srv.stop_evt.set(); self.thread.join(5)
        base.Guide.tearDown(self)

    # ---------------- 고정물
    def report(self, **kw):
        """로봇이 '눈 확인 대기'를 보고하는 상태. kw 로 한 값만 바꾼다."""
        d = dict(status='UNCONFIRMED_AFTER_INPUT_LOSS', need='OPERATOR_CHECK', boot='gb1', epoch=2, stamp='1000000001', ok=True,
                 request_id=7, mvid=self.mvid, seq=3, latched=True, reasons=[], uart={'seen': True, 'state': 'OK', 'age_s': 0.1, 'ok': True, 'epoch': 0})
        d.update(kw)
        r = self.f.robots['R']
        r['online'], r['state_ts'] = True, time.time()
        r.setdefault('first_seen', time.time()); r.setdefault('map_version', None); r.setdefault('map_meta', None); r['last_seen'] = time.time()   # robot_view가 읽는 항목
        r['state']['localization'] = {
            'status': d['status'], 'recovery_need': d['need'], 'request_id': d['request_id'], 'map_version_id': d['mvid'], 'initial_pose_seq': d['seq'],
            'amcl_pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'inputs': {'ok': d['ok'], 'reason': '', 'reasons': d['reasons'], 'boot': d['boot'], 'loc_epoch': d['epoch'], 'localization': 'INVALID',
                       'need': d['need'], 'pose_stamp': d['stamp']}}
        r['state']['onboard'] = {'safety': {'state': 'FAULT' if d['latched'] else 'NORMAL', 'latched': d['latched'], 'age_s': 0.1}, 'uart': d['uart']}

    def view(self):
        return self.f.navigation_view('R')

    def body(self, **kw):
        rc = self.view()['recovery']
        b = dict(rc['request'] or {}, action='POSE_CHECK', epoch=self.epoch, session_id=rc['session_id'])
        b.pop('request_id', None)
        b.update(kw)
        return b

    def call(self, path='/robots/R/navigation', method='POST', who='operator', body=None, port=None, auth=None):
        h = {'Content-Type': 'application/json', 'X-Visitor-Session': 's' * 24}
        if auth:
            h['Authorization'] = auth
        elif who:
            h['Authorization'] = 'Bearer ' + self.tok[who]
        req = urllib.request.Request(f'http://127.0.0.1:{port or self.port}/api/v1{path}', method=method,
                                     data=None if method == 'GET' else json.dumps(body or {}).encode(), headers=h)
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read() or b'{}')
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b'{}')

    def refused(self, body, code, who='operator'):
        st, d = self.call(body=body, who=who)
        self.assertEqual((st, (d.get('error') or {}).get('code')), (409, code), d)
        self.assertIsNone(self.f._nav_load('R').get('pose_check'))
        self.assertIsNone(self.f._nav_live_check('R'))

    # ---------------- 양성 대조 + 부작용 없음
    def test_accept_is_only_a_request(self):
        missions = len(self.db.q('SELECT 1 FROM missions'))
        before = dict(self.f.robots['R']['state']['onboard']['safety'])
        st, d = self.call(body=self.body())
        self.assertEqual(st, 202, d)
        live = self.f._nav_live_check('R')
        self.assertEqual((live['map_version_id'], live['by'], live['lease_epoch']), (self.mvid, 'operator', self.epoch))
        self.assertEqual(len(self.db.q('SELECT 1 FROM missions')), missions)              # 임무를 만들지도 되살리지도 않는다
        self.assertEqual(self.f.robots['R']['state']['onboard']['safety'], before)        # 안전 잠금은 그대로
        self.assertFalse(self.f._nav_localized('R', self.f._nav_load('R')))               # 요청만으로 확정되지 않는다
        self.assertIsNone(self.f.onboard_nav_context('R'))                               # 임무 허가 문맥도 열리지 않는다
        self.assertTrue(d['recovery']['sent'])
        kinds = [r['kind'] for r in self.db.q('SELECT kind FROM events')]
        self.assertIn('navigation_pose_checked', kinds)
        self.assertFalse([k for k in kinds if 'reset' in k])

    def test_admin_with_lease_allowed(self):
        self.f.lease_action('R', OPER, 'release', None)
        self.epoch = self.f.lease_action('R', ADMIN, 'acquire', 300)['epoch']
        self.assertEqual(self.call(body=self.body(), who='admin')[0], 202)

    def test_robot_view_carries_recovery(self):
        # 화면과 종단 시험이 실제로 읽는 것은 GET /robots/<id> 의 navigation 이다(12-04 종단 시험에서 누락 발견).
        st, d = self.call('/robots/R', 'GET')
        self.assertEqual(st, 200, d)
        rc = d['navigation']['recovery']
        self.assertTrue(rc['session_id'])
        self.assertEqual(len(rc['stages']), 6)
        b = dict(rc['request'], action='POSE_CHECK', epoch=self.epoch, session_id=rc['session_id']); b.pop('request_id')
        self.assertEqual(self.call(body=b)[0], 202)

    # ---------------- 권한
    def test_roles(self):
        b = self.body()
        for who in ('viewer', 'agent-R'):
            st, d = self.call(body=b, who=who)
            self.assertEqual(st, 403, (who, d))
        self.assertEqual(self.call(body=b, who=None)[0], 401)
        self.assertIsNone(self.f._nav_load('R').get('pose_check'))
        self.assertEqual(self.call(body=b)[0], 202)

    def test_lease_required(self):
        self.refused(self.body(), 'lease_required', who='admin')                         # 제어권 없는 관리자
        self.refused(self.body(epoch=self.epoch + 1), 'lease_required')
        self.refused(self.body(epoch=None), 'lease_required')
        self.assertEqual(self.call(body=self.body())[0], 202)

    def test_visitor_cannot_reach(self):
        link = self.f.create_visitor_link(ADMIN, {'label': 'qr', 'ttl_s': 3600})
        vis = 'Visitor ' + link['token']
        gw = self.gw.server_port
        self.assertEqual(self.call('/visitor/destinations', 'GET', auth=vis, port=gw)[0], 200)      # 양성 대조: Gateway 와 방문자 토큰은 살아 있다
        b = self.body()
        for path in ('/robots/R/navigation', '/visitor/robots/R/navigation', '/visitor/navigation', '/robots/R/gate-reset'):
            for method in ('GET', 'POST'):
                st, _ = self.call(path, method, auth=vis, body=b, port=gw)
                self.assertEqual(st, 404, (method, path))
        st, _ = self.call(auth='Bearer ' + self.tok['operator'], body=b, port=gw)       # 운영자 토큰을 들고 와도 Gateway 로는 못 간다
        self.assertEqual(st, 404)
        self.assertEqual(self.call(auth=vis, body=b)[0], 401)                            # 관제 서버에 직접 와도 방문자 토큰은 안 통한다
        self.assertEqual(self.call('/visitor/robots/R/navigation', auth=vis, body=b)[0], 404)
        self.assertIsNone(self.f._nav_load('R').get('pose_check'))

    # ---------------- 지도
    def test_other_map(self):
        self.refused(self.body(map_version_id=self.unv['map_version_id']), 'map_version_mismatch')
        self.refused(self.body(map_version_id=None), 'map_version_mismatch')
        old = self.body()
        self.report(mvid=self.unv['map_version_id'])                                     # 로봇이 다른 지도를 보고
        self.refused(old, 'nothing_to_check')
        self.report()
        self.assertEqual(self.call(body=self.body())[0], 202)

    def test_new_load_makes_old_click_stale(self):
        old = self.body()
        rec = self.f._nav_load('R'); rec['request_id'] = 8; self.f._nav_save('R', rec)
        self.report(request_id=8)
        self.refused(old, 'recovery_session_changed')
        self.assertEqual(self.call(body=self.body())[0], 202)

    def test_quarantine(self):
        old = self.body()
        self.call(body=old)
        self.assertIsNotNone(self.f._nav_live_check('R'))
        self.reg.quarantine_map_version(self.mvid, reason='unit', actor='t', actor_role='admin')
        self.assertIsNone(self.f._nav_live_check('R'))                                   # 접수 뒤 격리 → Agent 에 안 간다
        rec = self.f._nav_load('R'); rec.pop('pose_check'); self.f._nav_save('R', rec)
        self.assertIsNone(self.view()['recovery']['session_id'])
        self.refused(old, 'map_quarantined')

    def test_integrity(self):
        old = self.body()
        files = list(Path(self.tmp, 'map_store').rglob('map.pgm'))
        want = (self.f._nav_load('R') or {})['pgm_sha256']
        import hashlib
        hit = [p for p in files if hashlib.sha256(p.read_bytes()).hexdigest() == want]
        self.assertTrue(hit)
        for p in hit:
            os.chmod(p, 0o600); data = p.read_bytes(); p.write_bytes(data[:-1] + bytes([data[-1] ^ 0xFF]))
        self.refused(old, 'map_integrity_failed')

    # ---------------- 오래된·다른 복구 세션
    def test_stale_session(self):
        for change in (dict(epoch=3), dict(boot='gb2'), dict(stamp='2000000002')):
            self.report()
            old = self.body()
            self.report(**change)
            self.refused(old, 'recovery_session_changed')
        self.report()
        self.refused(self.body(session_id=None), 'recovery_session_changed')
        self.refused(self.body(session_id='0' * 20), 'recovery_session_changed')
        self.refused(self.body(loc_epoch='2'), 'recovery_session_changed')
        self.assertEqual(self.call(body=self.body())[0], 202)

    def test_not_waiting_or_unhealthy(self):
        old = self.body()
        for change in (dict(status='CONFIRMED', need=None), dict(status='WAIT_INITIAL_POSE', need='NEW_INITIAL_POSE'), dict(status='CONVERGING', need='AMCL_CONFIRM'),
                       dict(ok=False), dict(seq=4), dict(stamp=None)):
            self.report(**change)
            self.assertIsNone(self.view()['recovery']['session_id'], change)
            self.refused(old, 'nothing_to_check')
        self.report(); self.f.robots['R']['state_ts'] = time.time() - 10
        self.refused(old, 'nothing_to_check')
        self.report(); self.f.robots['R']['online'] = False
        self.refused(old, 'nothing_to_check')

    def test_agent_contract(self):
        old = self.body()
        self.f.robots['R']['agent']['safety_contract_version'] = 99
        st, d = self.call(body=old)
        self.assertEqual(st, 409, d)
        self.assertIsNone(self.f._nav_load('R').get('pose_check'))

    # ---------------- 중복
    def test_duplicate(self):
        b = self.body()
        self.assertEqual(self.call(body=b)[0], 202)
        first = self.f._nav_load('R')['pose_check']['id']
        st, d = self.call(body=b)
        self.assertEqual((st, d['error']['code']), (409, 'duplicate_request'))
        self.assertEqual(self.f._nav_load('R')['pose_check']['id'], first)
        rec = self.f._nav_load('R'); rec['pose_check']['at'] -= 11; self.f._nav_save('R', rec)
        self.assertEqual(self.call(body=self.body())[0], 202)                            # Agent 유효 시간이 지난 뒤의 재요청은 허용
        self.assertGreater(self.f._nav_load('R')['pose_check']['id'], first)

    def test_concurrent_double_click(self):
        b = self.body(); out = []
        ts = [threading.Thread(target=lambda: out.append(self.call(body=b)[0])) for _ in range(6)]
        for t in ts: t.start()
        for t in ts: t.join()
        self.assertEqual(sorted(out), [202] + [409] * 5)

    # ---------------- 접수 뒤 권한 변화
    def test_lease_change_after_click(self):
        self.assertEqual(self.call(body=self.body())[0], 202)
        self.assertIsNotNone(self.f._nav_live_check('R'))
        self.f.lease_action('R', OPER, 'release', None)
        self.assertIsNone(self.f._nav_live_check('R'))
        self.epoch = self.f.lease_action('R', OPER, 'acquire', 300)['epoch']             # 같은 사람이 다시 잡아도 옛 클릭은 살아나지 않는다
        self.assertIsNone(self.f._nav_live_check('R'))
        self.f.lease_action('R', ADMIN, 'force_release', None); self.f.lease_action('R', ADMIN, 'acquire', 300)
        self.assertIsNone(self.f._nav_live_check('R'))

    def test_delivery_to_agent(self):
        self.assertEqual(self.call(body=self.body())[0], 202)
        self.assertEqual(self.f.navigation_for_agent('R')['pose_check']['map_version_id'], self.mvid)
        self.f.lease_action('R', OPER, 'release', None)
        self.assertIsNone(self.f.navigation_for_agent('R')['pose_check'])

    # ---------------- 단계 표시
    def test_stages_are_separate(self):
        def states():
            return {s['key']: s['state'] for s in self.view()['recovery']['stages']}
        self.assertEqual(list(states()), ['link', 'sensor', 'match', 'human', 'session', 'permit'])
        self.assertEqual(states(), {'link': 'ok', 'sensor': 'ok', 'match': 'wait', 'human': 'wait', 'session': 'ok', 'permit': 'wait'})
        self.report(ok=False, reasons=['WHEEL_MISSING_OR_STALE'])
        self.assertEqual((states()['link'], states()['sensor'], states()['human']), ('wait', 'wait', 'unknown'))
        self.report(latched=False)
        self.assertEqual((states()['permit'], states()['match']), ('ok', 'wait'))          # 안전이 정상이어도 위치 확정과는 별개
        self.f.robots['R']['online'] = False
        self.assertEqual({v for k, v in states().items()}, {'unknown'})


if __name__ == '__main__':
    unittest.main()
