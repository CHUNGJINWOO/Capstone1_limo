"""저장 지도 선택 → Central 적용 확인 → 위치추정 확인 → 이동, 그리고 RMF 지도 결속. 소켓·ROS 없음(Central 보고는 모의)."""
import base64
import io
import struct
import unittest
import zlib

import test_d5_followup as follow
import test_d5_web_contract as web
import test_phase5_guide as baseline
from fleet_server import map_apply
from fleet_server.map_registry import parse_pgm_p5


def png(width, height, pixels, filters=None):
    """grid_png와 같은 형식(8비트 회색조). filters로 행별 PNG 필터를 지정해 복원기를 시험한다."""
    rows, previous = [], bytes(width)
    for y in range(height):
        line, mode = pixels[y * width:(y + 1) * width], (filters or [0])[y % len(filters or [0])]
        out = bytearray()
        for i in range(width):
            a, b, c = (line[i - 1] if i else 0), previous[i], (previous[i - 1] if i else 0)
            p = a + b - c
            paeth = a if abs(p - a) <= abs(p - b) and abs(p - a) <= abs(p - c) else (b if abs(p - b) <= abs(p - c) else c)
            out.append((line[i] - (0, a, b, (a + b) >> 1, paeth)[mode]) & 255)
        rows.append(bytes([mode]) + bytes(out)); previous = line

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(b''.join(rows))) + chunk(b'IEND', b''))


class Saved(web.Base):
    def setUp(self):
        super().setUp()
        self.mvid = self.fixture.mv['map_version_id']
        pgm = parse_pgm_p5(self.fixture.reg.read_bundle_file(self.mvid, 'map.pgm'))
        self.w, self.h, self.cells = pgm['width'], pgm['height'], pgm['canonical_bytes']
        self.uploads = 0
        # [D8] 합성 시험 지도는 시험 근거(method 'unit', field 아님)로 VERIFIED다. 모의 프로파일에서만 쓸 수 있음을 밝힌다.
        self.gate['safety_profile'] = {'profile': 'mock', 'drive_allowed_by_profile': True, 'required': [], 'evidence': {}}
        self.report()

    def select(self, mvid=None, action='select', who='admin', **over):
        return self.request('POST', '/api/v1/robots/R/central-map', who,
                            dict({'action': action, 'map_version_id': mvid or self.mvid, 'lease_epoch': self.lease['epoch']}, **over))

    def apply(self, cells=None, localized=True, upload=True, **meta):
        """모의 Central: 선택한 이름으로 저장 지도 모드를 보고하고 Agent가 격자를 올린다."""
        rec = self.f.central_map_selection('R')
        self.central_restarted(lambda: self.central.update(
            map_id=rec['central_map_id'], map_version=rec['central_map_version'], slam='SAVED_MAP',
            localization='CONFIRMED' if localized else 'UNCONFIRMED', central_session='cs-saved'))
        if upload:
            self.uploads += 1
            picture = png(self.w, self.h, cells or self.cells, filters=[0, 1, 2, 3, 4])
            self.f.ingest_map('R', self.uploads, dict({'width': self.w, 'height': self.h, 'resolution': 0.05, 'origin_x': -2.0,
                                                       'origin_y': -2.0, 'origin_yaw': 0.0, 'frame_id': 'map',
                                                       'map_id': rec['central_map_id'], 'map_version': rec['central_map_version']}, **meta),
                              base64.b64encode(picture).decode())
        self.report()

    def view(self):
        return self.f.central_map_view('R')

    def go(self, key='k1'):
        return self.mission(key, map_id=self.central['map_id'], map_version=self.central['map_version'])


class SelectionIsNotApplication(Saved):
    def test_selection_blocks_motion_until_verified(self):
        status, body = self.select()
        self.assertEqual(status, 202, body)
        self.assertEqual(body['state'], 'SELECTED_NOT_APPLIED')
        self.assertEqual(body['apply_instructions']['map_id'], self.mvid)
        self.assertTrue(body['apply_instructions']['map_yaml'].endswith('/map.yaml'))
        self.assertEqual(self.code(self.go()), 'saved_map_not_ready')
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        distributed = self.f.robot_view(self.f.robots['R'])['distributed']
        self.assertFalse(distributed['motion_allowed'])
        self.assertIn('SAVED_MAP_SELECTED_NOT_APPLIED', distributed['block_reasons'])
        self.assertNotIn('map_yaml', str(distributed))                       # 일반 조회에는 서버 파일 경로를 싣지 않는다
        self.assertEqual(self.rows('missions'), [])

    def test_name_match_without_grid_is_not_enough(self):
        self.select(); self.apply(upload=False)
        self.assertEqual(self.view()['state'], 'APPLIED_GRID_NOT_RECEIVED')
        self.assertEqual(self.code(self.go()), 'saved_map_not_ready')

    def test_grid_bound_to_other_map_does_not_count(self):
        self.select(); self.apply(map_id='other', map_version='v0')
        self.assertEqual(self.view()['state'], 'APPLIED_GRID_NOT_RECEIVED')

    def test_content_geometry_and_frame_mismatch(self):
        changed = bytearray(self.cells); changed[len(changed) // 2] = 0 if changed[len(changed) // 2] != 0 else 255
        cases = ((dict(cells=bytes(changed)), 'CONTENT'), (dict(resolution=0.1), 'RESOLUTION'), (dict(origin_x=-1.0), 'ORIGIN'),
                 (dict(origin_yaw=0.1), 'YAW'), (dict(frame_id='odom'), 'FRAME'))
        self.select()
        for change, name in cases:
            with self.subTest(name=name):
                self.apply(**change)
                view = self.view()
                self.assertEqual(view['state'], 'CONTENT_MISMATCH')
                self.assertIn(name, view['differences'])
                # 좌표계가 다르면 지도 그림 검사가 먼저 거부한다. 어느 쪽이든 임무는 만들어지지 않는다.
                self.assertEqual(self.code(self.go()), 'map_view_stale' if name == 'FRAME' else 'saved_map_not_ready')
                self.assertEqual(self.rows('missions'), [])

    def test_localization_must_be_confirmed(self):
        self.select(); self.apply(localized=False)
        self.assertEqual(self.view()['state'], 'LOCALIZATION_UNCONFIRMED')
        self.assertEqual(self.code(self.go()), 'saved_map_not_ready')
        self.assertEqual(self.rows('missions'), [])

    def test_verified_and_localized_allows_one_mission(self):
        # [D8] 이름의 'verified'가 실제 Registry 상태를 뜻하는지 확인한다(대조 자료: 임시 DB의 합성 지도).
        self.assertEqual(self.fixture.reg.get_map_version(self.mvid)['verification_status'], 'VERIFIED')
        self.select(); self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        from fleet_server.map_identity import identity_digest
        self.assertEqual(self.view()['central']['identity_sha256'],
                         identity_digest(self.f.central_map_selection('R')['expected']))   # Registry에서 계산한 값과 같다
        self.assertTrue(self.f.robot_view(self.f.robots['R'])['distributed']['motion_allowed'])
        status, body = self.go()
        self.assertEqual(status, 201, body)
        self.assertEqual(len([c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose']), 1)
        self.assertEqual(len(self.rows('commands', "type='navigate_to_pose'")), 1)

    def test_mismatch_during_mission_requests_cancel(self):
        self.select(); self.apply()
        mission_id = self.go()[1]['mission_id']
        command = self.rows('commands', "type='navigate_to_pose'")[0]['command_id']
        self.report(); self.ack(command, 'EXECUTING')
        changed = bytes(128 for _ in self.cells)
        self.apply(cells=changed)
        self.assertEqual(self.status_of(mission_id), 'CANCELING')

    def test_registry_tamper_or_quarantine_blocks(self):
        self.select(); self.apply()
        row = self.fixture.reg.one('SELECT storage_key FROM map_versions WHERE map_version_id=?', (self.mvid,))
        path = f"{self.fixture.reg.bundles_dir}/{row['storage_key']}/map.pgm"
        with open(path, 'rb') as handle:
            data = handle.read()
        import os
        os.chmod(path, 0o600)
        with open(path, 'wb') as handle:
            handle.write(data[:-1] + bytes([data[-1] ^ 255]))
        self.assertEqual(self.view()['state'], 'REGISTRY_MAP_INTEGRITY_FAILED')
        self.assertEqual(self.code(self.go()), 'saved_map_not_ready')


class NoSelectionCost(Saved):
    def test_live_mapping_never_decodes_the_picture(self):
        from unittest.mock import patch
        with patch.object(map_apply, 'decode_gray_png', side_effect=AssertionError('decoded without a selection')):
            self.upload_map()
            view = self.f.robot_view(self.f.robots['R'])['distributed']
        self.assertEqual((view['central_map']['state'], view['central_map']['central']['identity_sha256']), ('NONE', None))


class SelectionRules(Saved):
    def test_only_admin_with_own_lease(self):
        for who in ('operator', 'rmf', 'nobody'):
            self.assertIn(self.select(who=who)[0], (401, 403), who)
        self.assertEqual(self.code(self.select(lease_epoch=999)), 'lease_required')
        self.assertEqual(self.code(self.select(mvid='mv_missing')), 'unknown_map_version')
        self.assertEqual(self.code(self.select(action='apply')), 'bad_action')
        self.assertIsNone(self.f.central_map_selection('R'))

    def test_no_change_while_mission_unfinished_or_mapping(self):
        self.mission()
        self.assertEqual(self.code(self.select()), 'mission_active')
        self.setUp()
        self.gate['mapping'] = 'RUNNING'; self.report()
        self.assertEqual(self.code(self.select()), 'mapping_active')

    def test_mapping_start_needs_clear_and_clear_is_explicit(self):
        self.select(); self.apply()
        self.assertEqual(self.code(self.op('mapping_start')), 'saved_map_not_ready')
        for op in ('mapping_pause', 'mapping_stop', 'disarm'):
            self.assertEqual(self.op(op)[0], 202, op)
        # [D8] 선택을 지워도 Central이 저장 지도 모드를 보고하는 동안은 열리지 않는다. 실시간 SLAM 보고가 확인돼야 한다.
        self.assertEqual(self.select(action='clear')[1]['state'], 'SELECTION_REQUIRED')
        self.assertEqual(self.code(self.op('mapping_start')), 'saved_map_not_ready')
        self.central.update(slam='LIVE', map_id='slam-cs-saved', map_version='live'); self.report()      # 현재 세션의 실시간 지도
        self.assertEqual(self.view()['state'], 'NONE')
        self.assertEqual(self.op('mapping_start')[0], 202)

    def test_confirm_localization_is_allowed_before_ready(self):
        self.select(); self.apply(localized=False)
        self.assertEqual(self.op('confirm_localization')[0], 202)

    def test_broken_record_stays_blocked(self):
        self.f.db.x("INSERT OR REPLACE INTO meta(k,v) VALUES('central_map:R','{broken')")
        self.assertEqual(self.view()['state'], 'SELECTION_RECORD_INVALID')
        self.assertEqual(self.code(self.mission()), 'saved_map_not_ready')


class PngDecoder(unittest.TestCase):
    def test_all_filters_and_agent_encoder_roundtrip(self):
        cells = bytes((0, 128, 255)[(i * 7 + i // 5) % 3] for i in range(13 * 9))
        for filters in ([0], [1], [2], [3], [4], [4, 3, 2, 1, 0]):
            self.assertEqual(map_apply.decode_gray_png(png(13, 9, cells, filters)), (13, 9, cells), filters)
        try:
            import numpy as np
            from limo_robot_agent.pngmap import grid_png
            from PIL import Image                                            # noqa: F401
        except ImportError:
            self.skipTest('numpy/PIL not available for the agent encoder')
        grid = np.array([(-1, 0, 100, 40)[(i * 3 + i // 11) % 4] for i in range(64 * 48)], np.int8).reshape(48, 64)
        width, height, pixels = map_apply.decode_gray_png(grid_png(grid))
        want = np.full(grid.shape, 128, np.uint8); want[(grid >= 0) & (grid < 25)] = 255; want[grid >= 65] = 0
        self.assertEqual((width, height, pixels), (64, 48, np.flipud(want).tobytes()))

    def test_rejects_bad_input(self):
        good = png(4, 4, bytes(16))
        for bad in (b'', b'GIF89a', good[:40], png(4, 4, bytes(16)).replace(b'IHDR', b'XXXX')):
            with self.assertRaises((ValueError, zlib.error, struct.error)):
                map_apply.decode_gray_png(bad)
        with self.assertRaises(ValueError):
            map_apply.decode_gray_png(png(100, 100, bytes(10000)), max_cells=100)


class RmfContentBinding(follow.RmfBase):
    def submit(self, **kw):
        from unittest.mock import Mock
        runner = self.runner(**kw)
        runner._tick(); callback = Mock(); runner.follow_path([(1.0, 1.0, 0.0)], callback); runner._tick(); runner._tick()
        return runner

    def test_identity_hash_must_match_when_configured(self):
        self.runtime['central_map'] = {'central': {'identity_sha256': 'a' * 64}}
        runner = self.submit(expected_map=('floor-a', 'v1'), expected_identity_sha256='b' * 64)
        self.assertEqual((self.client.create_mission.call_count, runner.link), (0, 'MAP_BINDING_MISMATCH'))

    def test_missing_identity_hash_is_not_assumed(self):
        runner = self.submit(expected_map=('floor-a', 'v1'), expected_identity_sha256='b' * 64)
        self.assertEqual((self.client.create_mission.call_count, runner.link), (0, 'MAP_BINDING_MISMATCH'))

    def test_matching_identity_hash_submits(self):
        self.runtime['central_map'] = {'central': {'identity_sha256': 'b' * 64}}
        self.submit(expected_map=('floor-a', 'v1'), expected_identity_sha256='b' * 64)
        self.assertEqual(self.client.create_mission.call_count, 1)

    def test_bad_configured_hash_blocks(self):
        runner = self.submit(expected_map=('floor-a', 'v1'), expected_identity_sha256='short')
        self.assertEqual((self.client.create_mission.call_count, runner.link), (0, 'MAP_BINDING_UNCONFIGURED'))


if __name__ == '__main__':
    unittest.main()
