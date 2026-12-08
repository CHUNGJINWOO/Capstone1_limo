"""[D18 S1] 통합(LiDAR+Depth) 저장 지도: 등록 대조, 업로드 API, 목적지의 원본 결속, 방문객 표식. 실제 서버·Registry·HTTP. ROS·실차 아님."""
import base64
import os
import unittest
import urllib.parse

import test_d18_visitor_map as vm
import test_phase5_guide as base
from fleet_server.map_derivation import KIND, derivation_of
from fleet_server.map_registry import MapRegistryError

W = H = 80


def merged_pgm(**cells):
    """원본 base.pgm(80×80)의 칸을 바꾼 PGM. cells = {이름: (px, py, 값)}"""
    data = bytearray(base.pgm(w=W, h=H))
    head = len(data) - W * H
    for px, py, value in cells.values():
        data[head + py * W + px] = value
    return bytes(data)


ADD = {'low_box': (40, 40, 0), 'seen_in_unknown': (15, 65, 0)}          # 자유→점유 1, 미지→점유 1


class DerivedMap(vm.Published.__mro__[1]):                 # 방문객 지도 시험의 서버 준비를 그대로 쓴다
    policy = 'published'

    def setUp(self):
        super().setUp()
        self.source = self.register('fl1', 'lounge', W)                  # 원본(SLAM) 역할

    def revoke_source(self):
        """폐기는 VERIFIED에서만 되므로 먼저 검증 상태로 올린다."""
        self.reg.verify_map_version(self.source, status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin', reason='unit')
        self.reg.revoke_map_verification(self.source, reason='unit', actor='t', actor_role='admin')

    def merge(self, pgm=None, label='lounge_dm', floor='fl1', source=None, yaml=base.YAML, evidence=None, **extra):
        evidence = evidence or {'method': 'unit', 'derivation': {'kind': KIND, 'source_map_version_id': source or self.source}}
        return self.reg.register_map_bundle(floor_id=floor, label=label, yaml_bytes=yaml, pgm_bytes=pgm or merged_pgm(**ADD),
                                            verification_evidence=evidence, actor='t', actor_role='admin', **extra)['map_version']

    def refused(self, **kwargs):
        before = len(self.reg.q('SELECT 1 FROM map_versions'))
        with self.assertRaises(MapRegistryError) as caught:
            self.merge(**kwargs)
        self.assertEqual(len(self.reg.q('SELECT 1 FROM map_versions')), before, '거부된 지도가 저장됐다')
        return caught.exception

    def test_server_computes_the_derivation_and_keeps_it_after_verification(self):
        mv = self.merge()
        got = mv['verification_evidence']['derivation']
        self.assertEqual((got['source_map_version_id'], got['added_occupied_from_free'], got['added_occupied_from_unknown']),
                         (self.source, 1, 1))
        self.assertEqual(mv['verification_evidence']['sensors']['slam_raster'], {'lidar': True, 'depth': True})
        self.assertEqual(mv['verification_status'], 'UNVERIFIED')
        self.assertNotEqual(mv['map_version_id'], self.source)
        self.reg.verify_map_version(mv['map_version_id'], status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin',
                                    reason='unit')
        self.assertEqual(derivation_of(self.reg, mv['map_version_id']), got)
        self.assertIsNone(derivation_of(self.reg, self.source))

    def test_caller_cannot_supply_computed_values(self):
        self.refused(evidence={'method': 'unit', 'derivation': {'kind': KIND, 'source_map_version_id': self.source,
                                                                'added_occupied_from_free': 0}})
        self.refused(evidence={'method': 'unit', 'derivation': {'kind': 'other', 'source_map_version_id': self.source}})

    def test_cells_may_only_become_occupied(self):
        for name, cell in (('unknown_to_free', (16, 65, 254)), ('occupied_to_free', (55, 15, 254)),
                           ('occupied_to_unknown', (55, 15, 205)), ('free_to_unknown', (5, 5, 205))):
            with self.subTest(name):
                error = self.refused(pgm=merged_pgm(bad=cell, **ADD))
                self.assertEqual(error.detail['cells'], {name: 1}, error.detail)
        self.assertEqual(self.refused(pgm=merged_pgm(gray=(5, 5, 100))).detail['code'], 'derived_format')

    def test_grid_floor_source_and_posegraph_rules(self):
        moved = base.YAML.replace(b'[-2.0, -2.0, 0.0]', b'[-1.9, -2.0, 0.0]')
        self.assertEqual(self.refused(yaml=moved).detail['differs'], ['origin'])
        finer = base.YAML.replace(b'resolution: 0.05', b'resolution: 0.04')
        self.assertEqual(self.refused(yaml=finer).detail['differs'], ['resolution'])
        self.assertEqual(self.refused(pgm=base.pgm(w=81)).detail['differs'], ['size'])
        self.refused(floor='fl2')
        self.refused(source='nothing#000000000000')
        self.refused(posegraph_bytes=b'graph', posegraph_data_bytes=b'data')
        first = self.merge()['map_version_id']
        self.refused(source=first, label='dm_of_dm', pgm=merged_pgm(more=(41, 41, 0), **ADD))
        self.revoke_source()
        self.refused(label='after_revoke', pgm=merged_pgm(more=(42, 42, 0), **ADD))

    def test_same_version_without_derivation_is_not_silently_accepted(self):
        self.register_plain = self.reg.register_map_bundle(floor_id='fl1', label='lounge_dm', yaml_bytes=base.YAML,
                                                           pgm_bytes=merged_pgm(**ADD), verification_evidence={'method': 'unit'},
                                                           actor='t', actor_role='admin')
        with self.assertRaises(MapRegistryError):
            self.merge()
        first = self.merge(label='other_dm')
        again = self.merge(label='other_dm')
        self.assertEqual(first['map_version_id'], again['map_version_id'])

    def test_upload_api_checks_and_records(self):
        def upload(pgm, label):
            return self.call(0, 'POST', '/map-registry/maps', 'admin', {
                'floor_id': 'fl1', 'label': label, 'yaml_b64': base64.b64encode(base.YAML).decode(),
                'pgm_b64': base64.b64encode(pgm).decode(), 'lineage': {'mapping_mode': 'IMPORTED'},
                'derivation': {'kind': KIND, 'source_map_version_id': self.source}})
        st, body = upload(merged_pgm(**ADD), 'api_dm')
        self.assertEqual(st, 201, body)
        self.assertEqual(body['map_version']['verification_evidence']['derivation']['added_occupied_from_free'], 1)
        st, body = upload(merged_pgm(bad=(16, 65, 254)), 'api_bad')
        self.assertEqual(st, 422, body)
        self.assertIn('derived_cells_refused', str(body))

    def test_destination_binds_to_the_original_and_shows_on_both_maps(self):
        merged = self.merge()['map_version_id']
        d = self.dest('안내데스크', self.source, x=-0.5, y=0.5)
        picked = self.dest('창가', merged, x=-1.0, y=0.5)
        self.assertEqual((picked['map_version_id'], picked['picked_on_merged_map']), (self.source, merged), picked)
        # 통합 지도에만 있는 장애물 위: 원본은 빈 칸이지만 거부한다
        st, body = self.call(0, 'POST', '/guide/destinations', 'admin', {'name': '상자', 'map_version_id': merged, 'x': 0.025, 'y': -0.025})
        self.assertEqual((st, body['error']['code']), (409, 'destination_invalid'), body)
        self.publish(merged)
        view = self.see()[1]
        self.assertEqual(sorted(m['destination_id'] for m in view['markers']), sorted([d['destination_id'], picked['destination_id']]))
        self.assertEqual(view['map']['label'], '미검증 참고 지도')
        self.publish(self.source)
        self.assertEqual(len(self.see()[1]['markers']), 2)
        item = self.call(1, 'GET', '/visitor/destinations?floor_id=fl1', self.visitor, session='s' * 20)[1]['destinations'][0]
        self.assertFalse(item['available'])

    def test_markers_drop_when_the_original_is_revoked(self):
        merged = self.merge()['map_version_id']
        self.dest('안내데스크', self.source, x=-0.5, y=0.5)
        self.publish(merged)
        self.assertEqual(len(self.see()[1]['markers']), 1)
        self.revoke_source()
        view = self.see()[1]
        self.assertEqual((view['markers'], view['unmapped']), ([], 1), view)

    def published_merged(self):
        merged = self.merge()['map_version_id']
        self.dest('안내데스크', self.source, x=-0.5, y=0.5)
        self.assertEqual(self.publish(merged)[0], 200)
        self.assertEqual(self.see()[1]['map']['label'], '미검증 참고 지도')
        self.assertEqual(self.see('/visitor/floors/fl1/map.png')[0], 200)
        return merged

    def assert_hidden(self, merged):
        view = self.see()[1]
        self.assertEqual((view['map'], view['markers']), (None, []), view)
        self.assertEqual(self.see('/visitor/floors/fl1/map.png')[0], 404)
        st, body = self.publish(merged)
        self.assertEqual((st, body['error']['code']), (409, 'map_not_showable'), body)

    def test_merged_map_is_hidden_when_the_original_is_revoked(self):
        merged = self.published_merged()
        self.revoke_source()
        self.assert_hidden(merged)

    def test_merged_map_is_hidden_while_the_original_is_quarantined(self):
        merged = self.published_merged()
        path = '/map-registry/maps/%s/quarantine' % urllib.parse.quote(self.source, safe='')
        st, body = self.call(0, 'POST', path, 'admin', {'reason': 'unit test quarantine'})
        self.assertEqual(st, 200, body)
        self.assert_hidden(merged)

    def test_merged_map_is_hidden_when_the_original_file_changed(self):
        merged = self.published_merged()
        row = self.reg.one('SELECT storage_key FROM map_versions WHERE map_version_id=?', (self.source,))
        path = os.path.join(self.reg.bundles_dir, row['storage_key'], 'map.pgm')
        os.chmod(path, 0o600)
        with open(path, 'r+b') as f:
            f.seek(-1, 2); f.write(b'\x7f')
        self.assert_hidden(merged)

if __name__ == '__main__':
    unittest.main()
