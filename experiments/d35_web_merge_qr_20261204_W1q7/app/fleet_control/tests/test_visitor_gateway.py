"""[2026-12-04] 방문자 전용 Gateway의 접근 통제 + 안내 대기 요청이 남지 않는지(합성 자료, 루프백, 로봇 없음).

학습 메모: '거부' 시험은 반드시 같은 구성에서 '허용'이 되는 양성 대조와 함께 둔다.
그래야 서버가 아예 죽어서 모두 실패한 것을 '잘 막았다'고 세지 않는다.
"""
import hashlib
import http.client
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'server'))
sys.path.insert(0, str(HERE.parent / 'tools'))

import test_phase5_guide as base                      # noqa: E402  (지도·로봇 합성 고정물 재사용)
import visitor_gateway                                # noqa: E402
from fleet_server.auth import Auth, init_tokens       # noqa: E402
from fleet_server.http_api import Servers             # noqa: E402
from fleet_server.map_registry import canonical_to_png_bytes  # noqa: E402
from register_floorplans import install               # noqa: E402
import visitor_publication                              # noqa: E402
from fleet_server import publication                    # noqa: E402

SESSION = 's' * 24


class Fixture(unittest.TestCase):
    setUp0, navigate, dest = base.Guide.setUp, base.Guide.navigate, base.Guide.dest

    def tearDown(self):
        base.Guide.tearDown(self)

    def setUp(self):
        self.setUp0()
        self.d = self.dest()
        self.f.set_guide_service(base.OPER, {'robot_id': 'R', 'enabled': True})
        self.link = self.f.create_visitor_link(base.ADMIN, {'label': 'qr', 'ttl_s': 3600})
        self.auth = 'Visitor ' + self.link['token']

    def visitor(self, session=SESSION):
        return self.f.visitor_auth(self.auth, session)

    def requests(self):
        return {r['request_id']: (r['status'], r['reason']) for r in self.db.q('SELECT * FROM guide_requests')}

    def busy_and_queued(self):
        first = self.f.create_guide_request(self.visitor('a' * 24), {'destination_id': self.d['destination_id']})
        second = self.f.create_guide_request(self.visitor('b' * 24), {'destination_id': self.d['destination_id']})
        self.assertEqual((first['status'], second['status']), ('ACCEPTED', 'QUEUED'))   # 양성 대조: 대기열이 실제로 생긴다
        return first['request_id'], second['request_id']


class Leftovers(Fixture):
    def finish(self, rid):
        mission = self.db.one('SELECT mission_id FROM guide_requests WHERE request_id=?', (rid,))['mission_id']
        self.db.x("UPDATE missions SET status='SUCCEEDED' WHERE mission_id=?", (mission,))

    def test_queued_request_expires(self):
        first, second = self.busy_and_queued()
        self.db.x('UPDATE guide_requests SET created_at=? WHERE request_id=?', (time.time() - 601, second))
        self.finish(first)
        self.f.guide_tick()
        self.assertEqual(self.requests()[second], ('FAILED', 'QUEUE_EXPIRED'))
        self.assertEqual(len(self.db.q('SELECT 1 FROM missions')), 1)

    def test_offline_robot_leaves_no_queue_and_reconnect_runs_nothing(self):
        first, second = self.busy_and_queued()
        self.f.robots['R']['online'] = False
        self.f.guide_tick()
        self.assertEqual(self.requests()[second], ('FAILED', 'ROBOT_OFFLINE'))
        self.f.robots['R']['online'] = True
        self.finish(first)
        self.f.guide_tick()
        self.assertEqual(len(self.db.q('SELECT 1 FROM missions')), 1)

    def test_request_to_offline_robot_is_refused(self):
        self.f.robots['R']['online'] = False
        r = self.f.create_guide_request(self.visitor(), {'destination_id': self.d['destination_id']})
        self.assertEqual((r['status'], r['reason']), ('UNAVAILABLE', 'ROBOT_OFFLINE'))
        self.assertEqual(self.db.q('SELECT 1 FROM missions'), [])

    def test_server_restart_and_service_reopen_drop_queue(self):
        _, second = self.busy_and_queued()
        self.f._guide_schema = False                          # 새 서버 프로세스가 처음 안내 기능을 만질 때와 같다
        self.f._ensure_guide_schema()
        self.assertEqual(self.requests()[second], ('FAILED', 'SERVER_RESTARTED'))
        third = self.f.create_guide_request(self.visitor('c' * 24), {'destination_id': self.d['destination_id']})
        self.assertEqual(third['status'], 'QUEUED')
        self.f.lease_action('R', base.OPER, 'release', None)    # 서비스가 효력을 잃음
        self.epoch = self.f.lease_action('R', base.OPER, 'acquire', 300)['epoch']
        self.navigate(self.mv)
        self.f.set_guide_service(base.OPER, {'robot_id': 'R', 'enabled': True})
        self.assertEqual(self.requests()[third['request_id']], ('FAILED', 'SERVICE_REOPENED'))


class Gateway(Fixture):
    def setUp(self):
        super().setUp()
        self.root = Path(tempfile.mkdtemp(dir=self.tmp))
        src = self.root / 'input'
        src.mkdir()
        png = canonical_to_png_bytes(2, 2, bytes([0, 254, 205, 254]))
        scene = json.dumps(dict(label='Sample', basis='synthetic', height_m=2.4, floor=[0, 0, 4, 6], walls=[[0, 0, 4, 0]])).encode()
        floors = {}
        for fid, visible, plan in (('pub', True, True), ('secret', False, True), ('slamonly', True, False)):
            item = {'visitor_visible': visible, 'visitor_slam_visible': True, 'new_floor': {'building_id': 'bld', 'level_name': fid.upper()}}
            if plan:
                (src / f'{fid}.png').write_bytes(png)
                (src / f'{fid}.3d.json').write_bytes(scene)
                item.update(image_sha256=hashlib.sha256(png).hexdigest(), model3d={'sha256': hashlib.sha256(scene).hexdigest(), 'visitor_visible': visible})
            else:
                mv = self.reg.register_map_bundle(floor_id='fl1', label='slam', yaml_bytes=base.YAML, pgm_bytes=base.pgm(w=90), actor='t', actor_role='operator')['map_version']
                self.reg.create_floor('slamonly', 'bld', 'S', actor='t')
                mv = self.reg.register_map_bundle(floor_id='slamonly', label='slam', yaml_bytes=base.YAML, pgm_bytes=base.pgm(w=91), actor='t', actor_role='operator')['map_version']
                self.slam_id = mv['map_version_id']
                item = {'visitor_visible': True, 'visitor_slam_visible': True, 'slam_versions': [self.slam_id], 'slam_display_version': self.slam_id}
            floors[fid] = item
        manifest = src / 'catalog.json'
        manifest.write_text(json.dumps({'schema_version': 1, 'floors': floors}))
        install(Path(self.tmp), manifest)
        data = Path(self.tmp)
        visitor_publication.change(data, 'building', 'bld', True, by='test')
        for fid in ('fl1', 'pub', 'secret', 'slamonly'):       # secret 은 catalog 의 visitor_visible=False 가 승인보다 앞선다
            visitor_publication.change(data, 'floor', fid, True, by='test')
        init_tokens(str(self.root), str(self.root / 'sec'), ['R'])
        self.admin_token = (self.root / 'sec' / 'admin.token').read_text().strip()     # 합성 서버의 시험 토큰(출력하지 않음)
        self.auth_store = Auth(str(self.root))
        self.srv = Servers(self.f, self.auth_store, ['127.0.0.1'], 0, map_registry=self.reg)
        self.f.housekeeping = lambda: None                    # 합성 로봇 상태를 시간 경과로 바꾸지 않는다
        self.backend = self.srv.srvs[0].server_address[1]
        self.thread = threading.Thread(target=self.srv.serve_forever, daemon=True)
        self.thread.start()
        self.gw = visitor_gateway.serve(0, self.backend)
        threading.Thread(target=self.gw.serve_forever, daemon=True).start()

    def tearDown(self):
        self.gw.shutdown()
        self.gw.server_close()
        self.srv.stop_evt.set()
        self.thread.join(5)
        super().tearDown()

    def call(self, path, method='GET', auth='link', body=None, session=SESSION, client='203.0.113.1', port=None, headers=None):
        h = {'X-Forwarded-For': client}
        if auth == 'link':
            h['Authorization'] = self.auth
        elif auth:
            h['Authorization'] = auth
        if session:
            h['X-Visitor-Session'] = session
        h.update(headers or {})
        c = http.client.HTTPConnection('127.0.0.1', port or self.gw.server_port, timeout=10)
        try:
            c.request(method, path, body=None if body is None else (body if isinstance(body, bytes) else json.dumps(body)), headers=h)
            r = c.getresponse()
            data = r.read()
            return r.status, data, dict(r.getheaders())
        finally:
            c.close()

    def test_visitor_surface_allowed(self):
        for path in ('/', '/visitor.html', '/visitor.js', '/campus.js', '/floorplan-3d.js', '/vendor/three-display.js'):
            status, data, headers = self.call(path, auth=None)
            self.assertEqual(status, 200, path)
            self.assertIn('Content-Security-Policy', headers)
        self.assertEqual(self.call('/api/v1/visitor/catalog')[0], 200)
        self.assertEqual(self.call('/api/v1/visitor/destinations?q=Info')[0], 200)
        self.assertEqual(self.call('/api/v1/visitor/floorplans/pub')[0], 200)
        self.assertEqual(self.call('/api/v1/visitor/floorplans/pub/display')[0], 200)
        self.assertEqual(self.call('/api/v1/visitor/floorplans/pub/model3d')[0], 200)

    def test_everything_else_is_closed(self):
        admin = 'Bearer ' + self.admin_token
        direct = self.call('/api/v1/visitor-links', auth=admin, port=self.backend, session=None)
        self.assertEqual(direct[0], 200)                       # 양성 대조: 관제 서버 직접 접속은 된다
        paths = ['/index.html', '/app.js', '/guide_panel.js', '/map_view.js', '/api/v1/robots', '/api/v1/visitor-links',
                 '/api/v1/missions', '/api/v1/events', '/api/v1/maps', '/api/v1/floorplans/pub', '/api/v1/agent/hello',
                 '/api/v1/robots/R/estop', '/api/v1/robots/R/lease', '/api/v1/robots/R/mapping', '/api/v1/guide/service',
                 '/api/v1/visitor/../robots', '/api/v1/visitor/%2e%2e/robots', '/api/v1/visitor//catalog', '/vendor/../app.js',
                 f'/api/v1/visitor/floorplans/slamonly/slam/{self.slam_id}', '/api/v1/visitor/floorplans/../display',
                 '/api/v1/visitor/unknown', '/data/auth.json', '/secrets/admin.token', '//127.0.0.1/api/v1/robots']
        for path in paths:
            for method in ('GET', 'POST'):
                status, data, _ = self.call(path, method=method, auth=admin, body={} if method == 'POST' else None, client='203.0.113.9')
                self.assertEqual(status, 404, f'{method} {path}')
        for method in ('PUT', 'DELETE', 'PATCH', 'OPTIONS'):
            self.assertIn(self.call('/api/v1/visitor/catalog', method=method)[0], (405, 501), method)
        self.assertEqual(self.call('/api/v1/visitor/catalog', auth=admin, client='203.0.113.10')[0], 401)   # 운영자 토큰 거부
        self.assertEqual(self.call('/api/v1/visitor/catalog', auth=None, client='203.0.113.11')[0], 401)

    def test_private_floor_and_slam_originals(self):
        for suffix in ('', '/display', '/model3d'):
            self.assertEqual(self.call('/api/v1/visitor/floorplans/secret' + suffix)[0], 404, suffix)
        building = self.call('/api/v1/visitor/floorplans/building/bld/model3d')
        self.assertEqual(building[0], 200)
        self.assertNotIn(b'"secret"', building[1])
        catalog = self.call('/api/v1/visitor/catalog')[1]
        self.assertNotIn(b'"secret"', catalog)
        status, data, _ = self.call('/api/v1/visitor/floorplans/slamonly')
        meta = json.loads(data)
        self.assertEqual((status, meta['maps'], meta['alignment'], meta['display']), (200, [], None, None))
        self.assertNotIn(self.slam_id.encode(), data)
        visitor_publication.change(Path(self.tmp), 'floor', 'slamonly', True, by='test', slam=True)
        direct = self.call('/api/v1/visitor/floorplans/slamonly/display', port=self.backend)
        self.assertEqual(direct[0], 200)                       # 대조: 서버는 SLAM 영상을 줄 수 있는 설정이지만
        self.assertEqual(self.call('/api/v1/visitor/floorplans/slamonly/display')[0], 404)   # Gateway는 넘기지 않는다

    def test_no_operator_secret_reaches_visitor(self):
        secrets_ = [p.read_text().strip().encode() for p in sorted((self.root / 'sec').glob('*.token'))]
        self.assertGreaterEqual(len(secrets_), 2)                          # 합성 서버의 시험 토큰(값은 출력하지 않는다)
        self.assertEqual(set(self.link) & {'admin', 'operator', 'agent'}, set())
        self.assertRegex(self.link['path'], r'^/visitor\.html#t=[A-Za-z0-9_-]{32}$')   # QR 에 담기는 것은 방문자 토큰뿐
        seen = [json.dumps(self.link).encode()]
        for path in ('/', '/visitor.js', '/visitor.css', '/campus.js', '/floorplan.js', '/floorplan-3d.js',
                     '/api/v1/visitor/catalog', '/api/v1/visitor/destinations', '/api/v1/visitor/floorplans/pub',
                     '/api/v1/visitor/floorplans/pub/model3d', '/api/v1/visitor/floorplans/building/bld/model3d'):
            status, data, headers = self.call(path)
            self.assertEqual(status, 200, path)
            seen.append(data + json.dumps(headers).encode())
        for i, blob in enumerate(seen):
            self.assertFalse(any(x in blob for x in secrets_), f'secret in response #{i}')
            for word in (b'Bearer ', b'map_store', b'/home/', b'lease_epoch', b'robot_id'):
                if i >= 7:                                                 # API 응답(정적 파일 본문 제외)
                    self.assertNotIn(word, blob, f'{word!r} in response #{i}')

    def test_expired_and_revoked_links(self):
        self.assertEqual(self.call('/api/v1/visitor/catalog')[0], 200)
        self.db.x('UPDATE visitor_links SET expires_at=? WHERE link_id=?', (time.time() - 1, self.link['link_id']))
        self.assertEqual(self.call('/api/v1/visitor/catalog', client='203.0.113.20')[0], 401)
        self.db.x('UPDATE visitor_links SET expires_at=? WHERE link_id=?', (time.time() + 600, self.link['link_id']))
        self.assertEqual(self.call('/api/v1/visitor/catalog', client='203.0.113.21')[0], 200)
        self.f.revoke_visitor_link(base.ADMIN, self.link['link_id'])
        self.assertEqual(self.call('/api/v1/visitor/catalog', client='203.0.113.22')[0], 401)
        status = self.call('/api/v1/visitor/requests', 'POST', body={'destination_id': self.d['destination_id']}, client='203.0.113.23')[0]
        self.assertEqual(status, 401)
        self.assertEqual(self.db.q('SELECT 1 FROM missions'), [])

    def test_request_goes_through_mission_policy_without_duplicates(self):
        body = {'destination_id': self.d['destination_id']}
        status, data, _ = self.call('/api/v1/visitor/requests', 'POST', body=body)
        self.assertEqual(status, 201)
        rid = json.loads(data)['request_id']
        self.assertEqual(self.call('/api/v1/visitor/requests', 'POST', body=body)[0], 409)
        self.assertEqual(len(self.db.q('SELECT 1 FROM missions')), 1)
        self.assertEqual(self.call(f'/api/v1/visitor/requests/{rid}')[0], 200)
        self.assertEqual(self.call(f'/api/v1/visitor/requests/{rid}', session='z' * 24)[0], 404)
        self.assertEqual(self.call(f'/api/v1/visitor/requests/{rid}/cancel', 'POST', body={}, session='z' * 24)[0], 404)
        self.assertEqual(self.call(f'/api/v1/visitor/requests/{rid}/cancel', 'POST', body={})[0], 202)
        self.assertEqual(self.call('/api/v1/visitor/requests', 'POST', body=b'x' * 2000)[0], 413)
        self.assertEqual(self.call('/api/v1/visitor/destinations', 'POST', body={'name': 'x'})[0], 404)

    def test_attacker_cannot_lock_out_operator(self):
        bad = 'Visitor ' + 'w' * 32
        codes = [self.call('/api/v1/visitor/catalog', auth=bad, client='198.51.100.1')[0] for _ in range(8)]
        self.assertEqual(codes, [401] * 5 + [429] * 3)         # 같은 접속자는 Gateway에서 먼저 막힌다
        self.assertEqual(self.call('/api/v1/visitor/catalog', client='198.51.100.2')[0], 200)
        for i in range(3):                                      # 주소를 바꿔 가며 서버의 방문자 쪽 잠금까지 채운다
            for _ in range(5):
                self.call('/api/v1/visitor/catalog', auth=bad, client=f'198.51.100.{10 + i}')
        self.assertTrue(self.auth_store.locked_out('127.0.0.2'))
        self.assertFalse(self.auth_store.locked_out('127.0.0.1'))
        self.assertEqual(self.call('/api/v1/visitor-links', auth='Bearer ' + self.admin_token, port=self.backend, session=None)[0], 200)

    def test_backend_down(self):
        self.gw.shutdown()
        self.gw.server_close()
        self.gw = visitor_gateway.serve(0, 1)                   # 아무도 듣지 않는 포트
        threading.Thread(target=self.gw.serve_forever, daemon=True).start()
        status, data, _ = self.call('/api/v1/visitor/catalog')
        self.assertEqual(status, 502)
        self.assertNotIn(b'Traceback', data)


class DefaultDeny(Gateway):
    """승인 파일이 없거나 철회되면 방문자에게 아무것도 열리지 않는다(양성 대조는 부모 설정의 승인 상태)."""

    def setUp(self):
        super().setUp()
        self.data = Path(self.tmp)
        self.file = self.data / 'floorplans' / publication.PUBLICATION_FILE

    def open_state(self, client):
        catalog = json.loads(self.call('/api/v1/visitor/catalog', client=client)[1])
        dests = json.loads(self.call('/api/v1/visitor/destinations', client=client)[1])['destinations']
        codes = [self.call('/api/v1/visitor/floorplans/pub' + s, client=client)[0] for s in ('', '/display', '/model3d')]
        codes.append(self.call('/api/v1/visitor/floorplans/building/bld/model3d', client=client)[0])
        return sorted(f['floor_id'] for f in catalog['floors']), len(dests), codes

    def test_missing_or_broken_file_denies_everything(self):
        self.assertEqual(self.open_state('203.0.113.30'), (['fl1', 'pub', 'slamonly'], 1, [200] * 4))
        for text in (None, '{', '{"schema_version": 2}', '{"schema_version":1,"campus":{},"buildings":{"bld":{"public":"true"}},"floors":{"pub":{"public":"true"}}}'):
            if text is None:
                self.file.unlink()
            else:
                self.file.write_text(text)
            self.assertEqual(self.open_state('203.0.113.31'), ([], 0, [404] * 4), text)
            self.assertEqual(self.call('/api/v1/visitor/campus', client='203.0.113.31')[0], 404)
        status = self.call('/api/v1/visitor/requests', 'POST', body={'destination_id': self.d['destination_id']}, client='203.0.113.32')[0]
        self.assertEqual(status, 404)
        self.assertEqual(self.db.q('SELECT 1 FROM missions'), [])

    def test_revoking_publication_drops_waiting_request(self):
        first, second = self.busy_and_queued()
        visitor_publication.change(self.data, 'building', 'bld', False, by='test')
        mission = self.db.one('SELECT mission_id FROM guide_requests WHERE request_id=?', (first,))['mission_id']
        self.db.x("UPDATE missions SET status='SUCCEEDED' WHERE mission_id=?", (mission,))
        self.f.guide_tick()
        self.assertEqual(self.requests()[second], ('FAILED', 'DESTINATION_NOT_PUBLIC'))
        self.assertEqual(len(self.db.q('SELECT 1 FROM missions')), 1)

    def test_slam_needs_separate_approval(self):
        def maps():
            return json.loads(self.call('/api/v1/visitor/floorplans/slamonly', port=self.backend)[1])['maps']
        self.assertEqual(maps(), [])
        self.assertEqual(self.call('/api/v1/visitor/floorplans/slamonly/display', port=self.backend)[0], 404)
        visitor_publication.change(self.data, 'floor', 'slamonly', True, by='test', slam=True)
        self.assertEqual(len(maps()), 1)                                   # 대조: 승인하면 서버 직접 경로에서만 보인다
        self.assertEqual(self.call('/api/v1/visitor/floorplans/slamonly/display')[0], 404)

    def test_basement_and_roof_need_restricted_approval(self):
        self.f.map_registry.create_floor('bld_b1', 'bld', 'B1', actor='t')
        self.f.map_registry.create_floor('top', 'bld', 'ROOF', actor='t')
        for fid in ('bld_b1', 'top'):
            with self.assertRaisesRegex(ValueError, 'restricted'):
                visitor_publication.change(self.data, 'floor', fid, True, by='test')
        doc = publication.load(self.data / 'floorplans')
        doc['floors']['top'] = {'public': True}                            # 파일을 손으로 고쳐도 제한 승인이 없으면 닫힘
        self.assertFalse(publication.floor_published(doc, 'top', 'bld', 'ROOF'))
        doc = visitor_publication.change(self.data, 'floor', 'top', True, by='test', restricted=True)
        self.assertTrue(publication.floor_published(doc, 'top', 'bld', 'ROOF'))
        for fid, name, number, special in (('mc_b1', '', None, True), ('h_roof', '', None, True), ('x', '', -1, True),
                                           ('bld', 'F1', 1, False), ('h_107', 'H107', None, False)):
            self.assertEqual(publication.is_restricted(fid, name, {'floor_number': number}), special, fid)

    def test_campus_scope(self):
        root = self.data / 'floorplans'
        (root / 'campus.json').write_text(json.dumps({'schema_version': 1, 'buildings': [
            {'code': 'B', 'name': 'Open', 'point': [0.2, 0.2], 'building_id': 'bld', 'entry_floor_id': 'pub'},
            {'code': 'C', 'name': 'Closed', 'point': [0.5, 0.5], 'building_id': 'other', 'entry_floor_id': 'other_f1'}]}))
        self.assertEqual(self.call('/api/v1/visitor/campus')[0], 404)       # 캠퍼스 승인 전
        visitor_publication.change(self.data, 'campus', None, True, by='test')
        places = json.loads(self.call('/api/v1/visitor/campus')[1])['buildings']
        self.assertEqual([(p['code'], p.get('building_id'), p.get('entry_floor_id')) for p in places],
                         [('B', 'bld', 'pub'), ('C', None, None)])
        self.assertEqual(self.call('/api/v1/visitor/campus/image.png')[0], 404)


for _name in [n for n in vars(Gateway) if n.startswith('test_')]:
    setattr(DefaultDeny, _name, None)                       # 부모의 시험을 두 번 돌리지 않는다


if __name__ == '__main__':
    unittest.main(verbosity=2)
