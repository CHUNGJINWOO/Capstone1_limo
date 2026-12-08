"""[D18] 방문자 층 지도·목적지 표식. 실제 서버·Registry·HTTP(빈 loopback 포트). ROS·브라우저·실차 아님."""
import json
import math
import shutil
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.parse
import urllib.request

import d8_approval_fixture
import test_phase5_guide as base
from fleet_server.__main__ import Cfg
from fleet_server.auth import Auth, init_tokens
from fleet_server.db import DB
from fleet_server.http_api import Servers
from fleet_server.map_registry import MapRegistry
from fleet_server.service import Fleet

FORBIDDEN_KEYS = {'x', 'y', 'yaw', 'map_version_id', 'resolution', 'origin_x', 'origin_y', 'origin_yaw', 'pgm_sha256', 'content_sha256', 'robot_id'}


def keys_in(value):
    if isinstance(value, dict):
        for k, v in value.items():
            yield k
            yield from keys_in(v)
    elif isinstance(value, list):
        for v in value:
            yield from keys_in(v)


class VisitorMap(unittest.TestCase):
    policy = 'verified'

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, True)
        init_tokens(self.tmp, self.tmp + '/s', ['R'])
        self.reg = MapRegistry(self.tmp + '/map_registry.db', self.tmp + '/map_store')
        self.addCleanup(self.reg.close)
        self.reg.create_facility('fac', 'Campus', actor='t'); self.reg.create_building('bld', 'fac', 'H', actor='t')
        self.reg.create_floor('fl1', 'bld', '1F', actor='t'); self.reg.create_floor('fl2', 'bld', '2F', actor='t')
        self.verified = self.register('fl1', 'checked', 80, verified=True)
        self.raw = self.register('fl1', 'draft', 81)
        self.f = Fleet(DB(self.tmp + '/fleet.db'), Cfg(visitor_map_policy=self.policy))
        self.f.map_registry = self.reg
        self.srv = Servers(self.f, Auth(self.tmp), ['127.0.0.1'], 0, map_registry=self.reg, visitor_port=self.free_port(),
                           separate_surfaces=True)
        self.urls = ['http://127.0.0.1:%d' % s.server_address[1] for s in self.srv.srvs]
        t = threading.Thread(target=self.srv.serve_forever, daemon=True); t.start()
        self.addCleanup(t.join, 5); self.addCleanup(self.srv.stop_evt.set)
        self.token = {n: open('%s/s/%s.token' % (self.tmp, n)).read().strip() for n in ('admin', 'operator', 'viewer')}
        link = self.call(0, 'POST', '/visitor-links', 'admin', {'label': 'q', 'ttl_s': 600})[1]
        self.visitor = 'Visitor ' + link['token']

    @staticmethod
    def free_port():
        import socket
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            return s.getsockname()[1]

    def register(self, floor, label, width, verified=False, yaml=base.YAML):
        mv = self.reg.register_map_bundle(floor_id=floor, label=label, yaml_bytes=yaml, pgm_bytes=base.pgm(w=width), actor='t',
                                          actor_role='operator')['map_version']['map_version_id']
        if verified:
            self.reg.verify_map_version(mv, status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin', reason='unit')
            d8_approval_fixture.prove(self.reg, mv)
        return mv

    def call(self, listener, method, path, who, body=None, session=None):
        auth = who if who.startswith('Visitor ') else 'Bearer ' + self.token.get(who, who)
        headers = {'Authorization': auth, 'Content-Type': 'application/json'}
        if session:
            headers['X-Visitor-Session'] = session
        req = urllib.request.Request(self.urls[listener] + '/api/v1' + path, method=method,
                                     data=None if body is None else json.dumps(body).encode(), headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                data = r.read()
                return r.status, (json.loads(data) if r.headers.get('Content-Type', '').startswith('application/json') else data)
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b'{}')

    def see(self, path='/visitor/floors/fl1/map'):
        return self.call(1, 'GET', path, self.visitor, session='s' * 20)

    def dest(self, name, mv, x=0.0, y=0.0):
        st, d = self.call(0, 'POST', '/guide/destinations', 'admin', {'name': name, 'map_version_id': mv, 'x': x, 'y': y})
        self.assertEqual(st, 201, d)
        return d

    def publish(self, mvid, floor='fl1', who='admin'):
        return self.call(0, 'POST', '/guide/visitor-map', who, {'floor_id': floor, 'map_version_id': mvid})


class VerifiedOnly(VisitorMap):
    def test_destination_is_drawn_at_its_pixel_and_nothing_internal_is_sent(self):
        d = self.dest('안내데스크', self.verified, x=-0.5, y=0.5)
        st, view = self.see()
        self.assertEqual(st, 200, view)
        # 원점 (-2,-2), 0.05 m/px, 80x80: px = (-0.5+2)/0.05 = 30, py = 80 - (0.5+2)/0.05 = 30
        self.assertEqual(view['markers'], [{'destination_id': d['destination_id'], 'name': '안내데스크', 'area_id': None, 'px': 30.0, 'py': 30.0}])
        self.assertEqual((view['map']['width'], view['map']['height'], view['map']['verified'], view['map']['label']), (80, 80, True, None))
        self.assertEqual(set(keys_in(view)) & FORBIDDEN_KEYS, set())
        st, png = self.see('/visitor/floors/fl1/map.png')
        self.assertEqual((st, png[:8]), (200, b'\x89PNG\r\n\x1a\n'))

    def test_unverified_map_is_not_shown_and_cannot_be_published(self):
        self.dest('회의실', self.raw)
        st, view = self.see()
        self.assertEqual((st, view['map'], view['markers'], view['unmapped']), (200, None, [], 1), view)
        self.assertEqual(self.see('/visitor/floors/fl1/map.png')[0], 404)
        st, body = self.publish(self.raw)
        self.assertEqual((st, body['error']['code']), (409, 'visitor_map_policy_verified'))
        self.assertIsNone(self.see()[1]['map'])

    def test_verified_status_without_proof_is_not_shown(self):
        mv = self.register('fl2', 'flagonly', 82)
        self.reg.verify_map_version(mv, status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin', reason='unit')
        self.dest('방', mv)
        self.assertIsNone(self.see('/visitor/floors/fl2/map')[1]['map'])

    def test_revoked_quarantined_and_tampered_maps_disappear(self):
        for how in ('revoke', 'quarantine', 'tamper'):
            with self.subTest(how):
                self.setUp()
                self.dest('안내데스크', self.verified)
                self.assertIsNotNone(self.see()[1]['map'])
                if how == 'revoke':
                    self.reg.revoke_map_verification(self.verified, reason='unit', actor='t', actor_role='admin')
                elif how == 'quarantine':
                    st, _ = self.call(0, 'POST', '/map-registry/maps/%s/quarantine' % urllib.parse.quote(self.verified, safe=''), 'admin',
                                      {'reason': 'unit test quarantine'})
                    self.assertEqual(st, 200, _)
                else:
                    import os
                    row = self.reg.one('SELECT storage_key FROM map_versions WHERE map_version_id=?', (self.verified,))
                    path = os.path.join(self.reg.bundles_dir, row['storage_key'], 'map.pgm')
                    os.chmod(path, 0o600)
                    with open(path, 'r+b') as f:
                        f.seek(-1, 2); f.write(b'\x7f')          # 마지막 칸(원래 0)을 바꾼다
                self.assertIsNone(self.see()[1]['map'])
                self.assertEqual(self.see('/visitor/floors/fl1/map.png')[0], 404)

    def test_visitor_and_operator_surfaces_stay_separate(self):
        self.dest('안내데스크', self.verified)
        self.assertEqual(self.call(0, 'GET', '/visitor/floors/fl1/map', self.visitor, session='s' * 20)[0], 404)     # 관리 면
        self.assertEqual(self.call(1, 'GET', '/visitor/floors/fl1/map', 'admin', session='s' * 20)[0], 401)          # Bearer 거부
        self.assertEqual(self.call(1, 'GET', '/guide/visitor-map?floor_id=fl1', self.visitor, session='s' * 20)[0], 404)
        self.assertEqual(self.call(1, 'POST', '/guide/visitor-map', self.visitor, {'floor_id': 'fl1', 'map_version_id': None}, 's' * 20)[0], 404)
        for who in ('operator', 'viewer'):
            self.assertEqual(self.publish(None, who=who)[0], 403, who)
        self.assertEqual(self.see('/visitor/floors/..%2F..%2Fetc/map')[0], 404)
        self.assertEqual(self.see('/visitor/floors/none/map')[1]['map'], None)

    def test_markers_only_for_the_shown_map_version_and_busiest_wins(self):
        second = self.register('fl1', 'checked2', 83, verified=True)
        self.dest('a', self.verified)
        self.dest('b', second)
        self.dest('c', second, x=0.5)
        view = self.see()[1]
        self.assertEqual(sorted(m['name'] for m in view['markers']), ['b', 'c'])
        self.assertEqual(view['unmapped'], 1)
        admin = self.call(0, 'GET', '/guide/visitor-map?floor_id=fl1', 'viewer')[1]
        self.assertEqual((admin['shown_map_version_id'], admin['markers'], admin['unmapped']), (second, 2, 1))

    def test_rotated_origin_places_pixels_correctly(self):
        yaml = base.YAML.replace(b'[-2.0, -2.0, 0.0]', b'[-2.0, -2.0, 1.5707963267948966]')
        row = {'origin_x': -2.0, 'origin_y': -2.0, 'origin_yaw': math.pi / 2, 'resolution': 0.05, 'width': 80, 'height': 80}
        # 원점에서 지도 +u 방향은 map +y, +v 방향은 map -x
        self.assertEqual(self.f._pixel(row, -2.0, -2.0 + 1.0), (20.0, 80.0))
        self.assertEqual(self.f._pixel(row, -2.0 - 1.0, -2.0), (0.0, 60.0))
        self.assertIsNone(self.f._pixel(row, 0.0, 0.0))
        self.assertTrue(yaml)

    def test_display_does_not_change_movement_conditions(self):
        d = self.dest('안내데스크', self.verified)
        before = self.call(1, 'GET', '/visitor/destinations?floor_id=fl1', self.visitor, session='s' * 20)[1]['destinations'][0]
        self.see(); self.see('/visitor/floors/fl1/map.png')
        after = self.call(1, 'GET', '/visitor/destinations?floor_id=fl1', self.visitor, session='s' * 20)[1]['destinations'][0]
        self.assertEqual((before['available'], before['reason']), (after['available'], after['reason']))
        self.assertFalse(after['available'])                       # 서비스·로봇이 없으면 지도와 무관하게 이용 불가


class Published(VisitorMap):
    policy = 'published'

    def test_published_unverified_map_is_labelled_and_movement_stays_closed(self):
        self.dest('회의실', self.raw, x=-0.5, y=0.5)
        self.assertIsNone(self.see()[1]['map'])                    # 게시 전에는 보이지 않는다
        st, admin = self.publish(self.raw)
        self.assertEqual((st, admin['shown_verified'], admin['markers']), (200, False, 1), admin)
        view = self.see()[1]
        self.assertEqual((view['map']['verified'], view['map']['label'], len(view['markers'])), (False, '미검증 참고 지도', 1))
        self.assertIn('검증되지 않은', view['notice'])
        item = self.call(1, 'GET', '/visitor/destinations?floor_id=fl1', self.visitor, session='s' * 20)[1]['destinations'][0]
        self.assertEqual((item['available'], item['reason']), (False, 'MAP_NOT_VERIFIED'))
        request = self.call(1, 'POST', '/visitor/requests', self.visitor, {'destination_id': item['destination_id']}, 's' * 20)[1]
        self.assertEqual(request['status'], 'UNAVAILABLE', request)
        self.assertEqual(self.f.db.q('SELECT * FROM missions'), [])
        self.assertIsNone(self.publish(None)[1]['shown_map_version_id'])
        self.assertIsNone(self.see()[1]['map'])

    def test_publish_rejects_other_floor_and_revoked_and_falls_back_to_verified(self):
        self.dest('a', self.verified)
        st, body = self.publish(self.raw, floor='fl2')
        self.assertEqual((st, body['error']['code']), (409, 'map_not_showable'))
        self.publish(self.raw)
        self.assertEqual(self.see()[1]['map']['label'], '미검증 참고 지도')
        self.reg.revoke_map_verification(self.verified, reason='unit', actor='t', actor_role='admin')
        st, body = self.publish(self.verified)
        self.assertEqual((st, body['error']['code']), (409, 'map_not_showable'))
        self.setUp()
        self.dest('a', self.verified)
        view = self.see()[1]
        self.assertTrue(view['map']['verified'])                   # 게시가 없으면 검증 지도
        self.publish(self.verified)
        self.assertTrue(self.see()[1]['map']['verified'])


del VisitorMap

if __name__ == '__main__':
    unittest.main()
