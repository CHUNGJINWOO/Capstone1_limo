"""복구 검증 규칙의 오프라인 단위 시험(ROS 그래프·DDS 없음). 검증 수준: unit·static. 실제 slam_toolbox는 실행하지 않는다.

관측값(Observation)은 시험이 만든 가짜다. '이 관측이면 이렇게 판정한다'를 확인할 뿐, slam_toolbox가 그렇게 동작한다는 증거가 아니다.
시험 데이터는 임시 폴더에 새로 만들고, 손상 주입은 그 임시 사본에만 한다.
실행: python3 -s -B tests/restore1/test_restore_core.py  (ROS Humble source 뒤 — 체크포인트 fixture의 import 때문)
"""
import ast
import hashlib
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_map_checkpoint as fx                                     # noqa: E402  (FakeSaver·지도 fixture 재사용)

core = fx.core
import map_restore_core as restore                                   # noqa: E402

CAND = fx.CAND
write_json = fx.write_json
SESSION = fx.SESSION


def snapshot(n, edges=None, shift=0.0, first_id=1):
    return {'node_count': n, 'edge_count': n - 1 if edges is None else edges,
            'nodes': [[first_id + i, round(i * 0.2 + shift, 4), 0.5] for i in range(n)]}


class GraphFixture:
    """저장 전·후 그래프 메시지를 넣는다. 'after'는 serialize 뒤에 도착한 것처럼 수신 시각을 앞당긴다."""

    def __init__(self, saver, before=None, after=None):
        self.obs = core.GraphObserver(lambda raw: raw)
        self.before, self.after = before, after
        saver.during_graph = self._after

    def arm(self):
        if self.before is not None:
            self.obs.add(self.before)

    def _after(self):
        if self.after is not None:
            self.obs.add(self.after, time.monotonic() + 1.0)


class _Restore(fx._Base):
    def make(self, before=snapshot(10), after=snapshot(10), evidence=None, moving=False, graph=True):
        """확정 체크포인트 1개. 반환 폴더."""
        fixture = GraphFixture(self.saver, before, after)
        self.cp.graph = fixture.obs if graph else None
        self.cp.evidence = evidence
        fixture.arm()
        if moving:
            self.saver.during_graph = lambda: (setattr(self.saver, 'pose', (1.5, 0.25, 0.1)), fixture._after())
        d = self.good()
        self.saver.pose = (0.5, 0.25, 0.1)
        return d

    def report(self, d):
        return restore.static_verify(self.root, d)

    def work(self):
        return fx.tmpdir('restore_work_')

    def observation(self, report, **changes):
        """저장본과 정확히 같은 복구 관측."""
        classes, res, origin = report.ref
        data = np.where(classes == 1, 100, classes).astype(np.int8)
        grid = core.Grid(classes.shape[1], classes.shape[0], res, tuple(origin), 'map', 1, data.tobytes())
        after = (report.manifest.get('pose_graph_observed') or {}).get('after')
        obs = restore.Observation(service_returned=True, returncode=None, log_lines=['[INFO] loaded'], grid=grid,
                                  graph=None if not after else {k: after[k] for k in ('node_count', 'edge_count', 'nodes')},
                                  input_publishers=0, seconds_to_map=0.05)
        for k, v in changes.items():
            setattr(obs, k, v)
        return obs

    def tree_state(self):
        return {str(p.relative_to(self.root)): (p.stat().st_mtime_ns, hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else '')
                for p in sorted(self.root.rglob('*'))}


def flip_byte(path: Path, offset=-3):
    raw = bytearray(path.read_bytes())
    raw[offset] ^= 0x55
    path.write_bytes(bytes(raw))


def grid_with(grid, **kw):
    values = dict(width=grid.width, height=grid.height, resolution=grid.resolution, origin=grid.origin, frame_id=grid.frame_id,
                  stamp_ns=grid.stamp_ns, data=grid.data)
    values.update(kw)
    return core.Grid(**values)


class AnchorAndRecordTest(_Restore):
    def test_anchor_written_for_confirmed(self):
        d = self.make()
        a = json.loads((d.parent / 'anchors' / 'ckpt_000001.json').read_text())
        self.assertEqual(a['manifest_sha256'], hashlib.sha256((d / 'manifest.json').read_bytes()).hexdigest())
        self.assertEqual((a['dir'], a['session']), ('ckpt_000001', SESSION))

    def test_anchor_failure_means_not_confirmed_and_previous_kept(self):
        previous = self.make()
        real = self.store.write_json
        def failing(path, value):
            if Path(path).parent.name == 'anchors':
                raise OSError(28, 'No space left on device')
            real(path, value)
        self.store.write_json = failing
        r = self.cp.run_once('PERIODIC')
        self.assert_previous_preserved(previous, r, 'DISK_FULL')

    def test_graph_record(self):
        m = json.loads((self.make(snapshot(10), snapshot(12)) / 'manifest.json').read_text())
        g = m['pose_graph_observed']
        self.assertTrue(g['available'])
        self.assertEqual((g['before']['node_count'], g['after']['node_count'], len(g['after']['nodes'])), (10, 12, 12))
        self.assertNotIn('nodes', g['before'])
        self.assertIsNone(m['localization_evidence'])

    def test_graph_record_unavailable_cases(self):
        old_wait = core.GRAPH_WAIT_S
        core.GRAPH_WAIT_S = 0.3
        self.addCleanup(setattr, core, 'GRAPH_WAIT_S', old_wait)
        for kwargs, reason in (({'graph': False}, 'NO_OBSERVER'), ({'before': None}, 'NO_RECENT_MESSAGE_BEFORE'),
                               ({'after': None}, 'NO_MESSAGE_AFTER')):
            m = json.loads((self.make(**kwargs) / 'manifest.json').read_text())
            self.assertEqual((m['pose_graph_observed']['available'], m['pose_graph_observed']['reason']), (False, reason), kwargs)
            self.assertLess(m['times']['graph_wait_s'], 1.0)

    def test_stale_before_decode_error_and_early_after(self):
        obs = core.GraphObserver(lambda raw: raw)
        obs.add(snapshot(3), time.monotonic() - core.GRAPH_MAX_AGE_S - 1)
        self.assertIsNone(obs.before(time.monotonic()))
        def boom(raw):
            raise ValueError('bad')
        bad = core.GraphObserver(boom)
        bad.add(b'x')
        self.assertIsNone(bad.before(time.monotonic()))
        old_wait = core.GRAPH_WAIT_S
        core.GRAPH_WAIT_S = 0.3
        self.addCleanup(setattr, core, 'GRAPH_WAIT_S', old_wait)
        early = core.GraphObserver(lambda raw: raw)
        t = time.monotonic()
        early.add(snapshot(3), t + core.GRAPH_SETTLE_S / 2)          # serialize 직후 너무 이른 메시지는 쓰지 않는다
        self.assertIsNone(early.after(t, threading.Event()))
        self.assertIsNone(core.GraphObserver(lambda r: r).before(time.monotonic()))

    def test_abort_stops_graph_wait(self):
        obs = core.GraphObserver(lambda raw: raw)
        abort = threading.Event()
        abort.set()
        t0 = time.monotonic()
        self.assertIsNone(obs.after(t0, abort))
        self.assertLess(time.monotonic() - t0, 0.5)

    def test_map_change_during_graph_wait_keeps_consistency(self):
        fixture = GraphFixture(self.saver, snapshot(5), snapshot(5))
        real_after = fixture.obs.after
        def after(t_done, abort):
            self.history.add(fx.make_grid(seed=3, stamp=9))
            return real_after(t_done, abort)
        fixture.obs.after = after
        self.cp.graph = fixture.obs
        fixture.arm()
        m = json.loads((self.good() / 'manifest.json').read_text())
        self.assertEqual(m['consistency']['level'], 'CONSISTENT')

    def test_graph_snapshot_parsing(self):
        def marker(ns, i, x=0.0, action=0, points=()):
            return NS(ns=ns, id=i, action=action, points=list(points), pose=NS(position=NS(x=x, y=2.0)))
        markers = [marker(core.GRAPH_NODE_NS, 2, 1.00004), marker(core.GRAPH_NODE_NS, 1), marker(core.GRAPH_NODE_NS, 9, action=3),
                   marker('other', 5), marker(core.GRAPH_EDGE_NS, 0, points=[0] * 6)]
        s = core.graph_snapshot(markers)
        self.assertEqual((s['node_count'], s['edge_count'], s['nodes'][1]), (2, 3, [2, 1.0, 2.0]))
        self.assertIsNone(core.graph_snapshot(markers[:2])['edge_count'])


class SchemaTest(_Restore):
    def test_new_checkpoints_are_v2_and_legacy_is_view_only(self):
        d = self.make()
        m = json.loads((d / 'manifest.json').read_text())
        self.assertEqual(m['schema'], 'limo.map_checkpoint/2')
        legacy = dict(m, schema='limo.map_checkpoint/1')
        for key in ('pose_graph_observed', 'localization_evidence'):
            legacy.pop(key)
        write_json(d / 'manifest.json', legacy)
        a = d.parent / 'anchors' / (d.name + '.json')
        raw = (d / 'manifest.json').read_bytes()
        write_json(a, dict(json.loads(a.read_text()), manifest_sha256=hashlib.sha256(raw).hexdigest(), manifest_bytes=len(raw)))
        core.CheckpointStore.verify(d)                                 # 이전 형식도 보존 검증은 통과
        r = self.report(d)
        self.assertEqual((r.status['manifest'], r.status['raster'], r.graph_load_permitted), ('LEGACY_SCHEMA', 'OK', False))
        use = restore.usage(r, None, restore.localization_status(r))
        self.assertEqual((use['view_map'], use['mapping_resume'], use['saved_map_navigation']),
                         ('UNTRUSTED_VIEW_ONLY', 'BLOCKED', 'BLOCKED'))

    def test_unknown_schema_or_missing_field_rejected(self):
        for edit_ in (lambda m: m.update(schema='limo.map_checkpoint/3'), lambda m: m.pop('pose_graph_observed'),
                      lambda m: m.pop('localization_evidence'), lambda m: m['integrity'].pop('yaml_origin_error_m'),
                      lambda m: m['times'].update(graph_wait_s=-1)):
            d = self.make()
            m = json.loads((d / 'manifest.json').read_text())
            edit_(m)
            write_json(d / 'manifest.json', m)
            r = self.report(d)
            self.assertEqual((r.status['manifest'], r.graph_load_permitted), ('MANIFEST_INVALID', False))

    def test_node_list_bounded(self):
        old = core.GRAPH_NODES_MAX
        core.GRAPH_NODES_MAX = 8
        self.addCleanup(setattr, core, 'GRAPH_NODES_MAX', old)
        d = self.make(snapshot(10), snapshot(10))
        g = json.loads((d / 'manifest.json').read_text())['pose_graph_observed']
        self.assertEqual((g['after']['nodes'], g['after']['nodes_omitted'], g['after']['node_count']), (None, True, 10))
        r = self.report(d)
        obs = self.observation(r, graph=snapshot(10))
        v = restore.judge(r, obs)
        self.assertEqual((v['verdict'], v['graph_state']), (restore.REVIEW, 'COUNT_WITHIN_BOUNDS'), v)
        core.GRAPH_NODES_MAX = old
        big = snapshot(old)
        d = self.make(big, big)
        self.assertLess((d / 'manifest.json').stat().st_size, 256 * 1024)


class HintTest(unittest.TestCase):
    def test_rules(self):
        h = core.localization_hints
        idle = {'mapping': 'IDLE', 'block_reasons': ['LOCALIZATION_INVALID:NO_MAP_TF', 'NOT_ARMED'],
                'localization': {'ok': False, 'reason': 'NO_MAP_TF'}}
        self.assertEqual(h(idle), [])
        stall = dict(idle, last_invalidation='EDGE_SAFETY_BLOCKED:STALL_LATCHED')
        self.assertEqual(h(stall), ['EDGE_SAFETY_BLOCKED:STALL_LATCHED'])
        self.assertIn('EDGE_SAFETY_BLOCKED:FAILSAFE_ICP_DEGRADED',
                      h({'mapping': 'PAUSED', 'block_reasons': ['EDGE_SAFETY_BLOCKED:FAILSAFE_ICP_DEGRADED']}))
        run = {'mapping': 'RUNNING', 'localization': {'ok': False, 'reason': 'TF_STALE'}, 'block_reasons': []}
        self.assertIn('LOCALIZATION_INVALID:TF_STALE', h(run))
        self.assertEqual(h({'mapping': 'RUNNING', 'localization': {'ok': True, 'reason': 'OK'}, 'block_reasons': ['NOT_ARMED']}), [])
        self.assertEqual(h('garbage'), [])

    def test_evidence_accumulates_and_never_says_ok(self):
        e = core.LocalizationEvidence()
        self.assertEqual(e.snapshot('s')['assessment'], 'UNASSESSED')
        e.observe('s', [], 1.0)
        self.assertEqual(e.snapshot('s')['assessment'], 'UNASSESSED')
        e.observe('s', ['STALL'], 2.0)
        e.observe('s', [], 3.0)
        snap = e.snapshot('s')
        self.assertEqual((snap['assessment'], snap['hints'], snap['observed_since_wall']), ('SUSPECT_AUTOMATIC_HINT', {'STALL': 2.0}, 1.0))
        self.assertEqual(e.snapshot('other')['hints'], {})


class StaticVerifyTest(_Restore):
    def expect(self, d, **codes):
        r = self.report(d)
        for key, code in codes.items():
            self.assertEqual(r.status[key], code, (key, r.status))
        return r

    def test_good(self):
        r = self.expect(self.make(), manifest='OK', anchor='OK', raster='OK', posegraph='OK', data='OK')
        self.assertTrue(r.graph_load_permitted)

    def assert_refused(self, d, store=None):
        """정적 검증이 실패하면 loader를 부르지 않고, 작업 사본도 만들지 않는다."""
        r = restore.static_verify(store or self.root, d)
        self.assertFalse(r.graph_load_permitted, r.status)
        calls, work = [], self.work()
        result = restore.run_graph_restore(r, work, lambda copy: calls.append(copy))
        self.assertEqual((result['verdict'], calls, list(work.iterdir())), (restore.NOT_ATTEMPTED, [], []))
        return r

    def test_corrupted_posegraph_and_data_are_reported_separately(self):
        for name, key, other in (('graph.posegraph', 'posegraph', 'data'), ('graph.data', 'data', 'posegraph')):
            for damage, code in (('half', 'SIZE_MISMATCH'), ('flip', 'HASH_MISMATCH'), ('gone', 'FILE_MISSING')):
                d = self.make()
                p = d / name
                if damage == 'half':
                    p.write_bytes(p.read_bytes()[:p.stat().st_size // 2])
                elif damage == 'flip':
                    flip_byte(p)
                else:
                    p.rename(d / (name + '.moved'))                   # 임시 시험 데이터
                r = self.assert_refused(d)
                self.assertEqual((r.status[key], r.status[other], r.status['raster']), (code, 'OK', 'OK'), (name, damage))
                self.assertTrue(r.raster_usable)

    def test_symlinked_file_rejected(self):
        d = self.make()
        (d / 'graph.data').rename(d / 'real.data')
        (d / 'graph.data').symlink_to(d / 'real.data')
        self.assertEqual(self.assert_refused(d).status['data'], 'FILE_MISSING')

    def test_raster_damage(self):
        for name, damage in (('map.pgm', flip_byte), ('map.yaml', lambda p: p.write_text(p.read_text().replace('0.05', '0.10')))):
            d = self.make()
            damage(d / name)
            r = self.assert_refused(d)
            self.assertIn(r.status['raster'], ('HASH_MISMATCH', 'SIZE_MISMATCH'))
            self.assertFalse(r.raster_usable)

    def reanchor(self, d, manifest):
        write_json(d / 'manifest.json', manifest)
        raw = (d / 'manifest.json').read_bytes()
        a = d.parent / 'anchors' / (d.name + '.json')
        old = json.loads(a.read_text())
        write_json(a, dict(old, manifest_sha256=hashlib.sha256(raw).hexdigest(), manifest_bytes=len(raw)))

    def test_raster_content_checked_even_when_hash_matches(self):
        """해시가 맞아도 manifest의 좌표계 정보·칸 수와 내용이 다르면 거부(확정 때의 기록과 불일치)."""
        for edit, code in ((lambda m: m['frame'].update(width=41), 'RASTER_SIZE_MISMATCH'),
                           (lambda m: m['frame'].update(resolution=0.1), 'RASTER_RESOLUTION_MISMATCH'),
                           (lambda m: m['frame'].update(origin=[-2.0, -0.75, 0.0]), 'RASTER_ORIGIN_MISMATCH'),
                           (lambda m: m['integrity']['cells'].update(free=1), 'RASTER_CELL_COUNT_MISMATCH')):
            d = self.make()
            m = json.loads((d / 'manifest.json').read_text())
            edit(m)
            self.reanchor(d, m)
            self.assertEqual(self.assert_refused(d).status['raster'], code)

    def test_bad_graph_header_with_matching_hash(self):
        d = self.make()
        (d / 'graph.data').write_bytes(b'Z' * 200)
        m = json.loads((d / 'manifest.json').read_text())
        m['files']['data'].update(size=200, sha256=hashlib.sha256(b'Z' * 200).hexdigest())
        self.reanchor(d, m)
        self.assertEqual(self.assert_refused(d).status['data'], 'POSEGRAPH_INVALID')

    def test_manifest_and_anchor_trust(self):
        d = self.make()
        m = json.loads((d / 'manifest.json').read_text())
        m['consistency']['level'] = 'CONSISTENT'
        m['trigger'] = 'EDITED'
        write_json(d / 'manifest.json', m)                            # 앵커는 그대로 → manifest 사후 수정 검출
        r = self.assert_refused(d)
        self.assertEqual(r.status['anchor'], 'ANCHOR_MISMATCH')
        self.assertFalse(r.raster_usable)
        d = self.make()
        (d / 'manifest.json').write_bytes((d / 'manifest.json').read_bytes()[:40])
        self.assertEqual(self.assert_refused(d).status['manifest'], 'MANIFEST_INVALID')
        d = self.make()
        (d.parent / 'anchors' / (d.name + '.json')).write_text('{')
        self.assertEqual(self.assert_refused(d).status['anchor'], 'ANCHOR_INVALID')
        d = self.make()
        (d.parent / 'anchors' / (d.name + '.json')).rename(d.parent / 'anchors' / 'moved')
        r = self.assert_refused(d)
        self.assertEqual((r.status['anchor'], r.status['raster']), ('ANCHOR_MISSING', 'OK'))
        use = restore.usage(r, None, restore.localization_status(r))
        self.assertEqual((use['view_map'], use['saved_map_navigation'], use['mapping_resume']),
                         ('UNTRUSTED_VIEW_ONLY', 'BLOCKED', 'BLOCKED'))

    def test_location_rules(self):
        d = self.make()
        staging = d.parent / 'ckpt_000009.staging'
        shutil.copytree(d, staging)
        self.assertEqual(self.assert_refused(staging).status['manifest'], 'NOT_CONFIRMED_STAGING')
        self.assertEqual(self.assert_refused(d, store=fx.tmpdir('otherstore_')).status['manifest'], 'OUTSIDE_STORE')
        moved = self.root / 'othersession' / d.name
        shutil.copytree(d, moved)
        self.assertEqual(self.assert_refused(moved).status['manifest'], 'MANIFEST_INVALID')
        link = d.parent / 'ckpt_000077'
        link.symlink_to(d, target_is_directory=True)
        self.assertEqual(self.assert_refused(link).status['manifest'], 'NOT_A_CHECKPOINT_DIR')


class GateTest(_Restore):
    def test_copy_cannot_be_forged(self):
        with self.assertRaises(restore.RestoreError):
            restore.VerifiedCopy(object(), self.root, {})

    def test_loader_gets_verified_private_copy(self):
        d = self.make()
        r, seen = self.report(d), []
        def loader(copy):
            seen.append(copy)
            self.assertIsInstance(copy, restore.VerifiedCopy)
            self.assertNotIn(self.root, copy.directory.parents)
            self.assertEqual((copy.directory / 'graph.data').read_bytes(), (d / 'graph.data').read_bytes())
            self.assertEqual((copy.directory / 'graph.data').stat().st_mode & 0o777, 0o400)
            copy.reverify()
            return self.observation(r)
        result = restore.run_graph_restore(r, self.work(), loader)
        self.assertEqual((result['verdict'], len(seen)), (restore.VERIFIED, 1), result)

    def test_work_dir_rules(self):
        r = self.report(self.make())
        for work, code in ((self.root / 'w', 'WORK_DIR_OVERLAPS_STORE'), (self.root.parent, 'WORK_DIR_OVERLAPS_STORE'),
                           (Path('/dev/shm/d5_never_created'), 'WORK_DIR_IN_SHM')):
            result = restore.run_graph_restore(r, work, lambda c: self.fail('loader called'))
            self.assertEqual(result['reasons'], [code])
        self.assertFalse(Path('/dev/shm/d5_never_created').exists())

    def test_source_corrupted_after_static_check_is_not_loaded(self):
        d = self.make()
        r = self.report(d)
        flip_byte(d / 'graph.posegraph')                              # 정적 검증 뒤, 사본 만들기 전 손상
        result = restore.run_graph_restore(r, self.work(), lambda c: self.fail('loader called'))
        self.assertEqual((result['verdict'], result['reasons']), (restore.NOT_ATTEMPTED, ['COPY_HASH_MISMATCH']))

    def test_copy_tampered_before_request(self):
        r = self.report(self.make())
        def loader(copy):
            p = copy.directory / 'graph.data'
            p.chmod(0o600)
            flip_byte(p)
            copy.reverify()
            self.fail('reverify must raise')
        result = restore.run_graph_restore(r, self.work(), loader)
        self.assertEqual((result['verdict'], result['reasons']), (restore.FAILED, ['COPY_HASH_MISMATCH']))

    def test_loader_crash_is_failure(self):
        r = self.report(self.make())
        def loader(copy):
            raise RuntimeError('spawn failed')
        self.assertEqual(restore.run_graph_restore(r, self.work(), loader)['verdict'], restore.FAILED)

    def test_source_change_during_verification_fails(self):
        d = self.make()
        r = self.report(d)
        def loader(copy):
            flip_byte(d / 'map.pgm')
            return self.observation(r)
        result = restore.run_graph_restore(r, self.work(), loader)
        self.assertEqual(result['verdict'], restore.FAILED)
        self.assertIn('SOURCE_CHANGED_DURING_VERIFICATION', result['reasons'])

    def test_store_untouched_on_success_failure_and_survey(self):
        old, bad = self.make(), self.make()
        flip_byte(bad / 'graph.data')
        before = self.tree_state()
        r = self.report(old)
        restore.run_graph_restore(r, self.work(), lambda c: self.observation(r))
        restore.run_graph_restore(r, self.work(), lambda c: self.observation(r, grid=None))
        restore.run_graph_restore(self.report(bad), self.work(), lambda c: self.fail('called'))
        restore.survey(self.root)
        restore.localization_status(r)
        restore.write_report(self.work(), self.root, restore.usage(r, None, restore.localization_status(r)), write_json)
        self.assertEqual(self.tree_state(), before)
        with self.assertRaises(restore.RestoreError):
            restore.write_report(self.root / 'reports', self.root, {}, write_json)

    def test_survey_fallback_without_choosing(self):
        a = self.make()
        b = self.make()
        c = self.make()
        flip_byte(c / 'graph.posegraph')
        flip_byte(b / 'map.pgm')
        self.saver.graph_mode = 'fail'
        self.cp.run_once('PERIODIC')
        s = restore.survey(self.root)
        self.assertEqual((s['latest_raster_usable'], s['latest_graph_load_permitted']), (str(c), str(a)))
        self.assertEqual([Path(e['checkpoint']).name for e in s['checkpoints']], [c.name, b.name, a.name])
        self.assertEqual(len(s['unfinished']), 1)
        self.assertIn('NO_AUTO_RESTORE', s['restore_policy'])
        self.assertEqual(self.store.latest_valid()[0], a)              # 기존 reader도 이전 정상본을 찾는다


class JudgeTest(_Restore):
    def setUp(self):
        super().setUp()
        self.r = self.report(self.make())

    def verdict(self, report=None, **changes):
        report = report or self.r
        return restore.judge(report, self.observation(report, **changes))

    def expect_failed(self, reason, **changes):
        v = self.verdict(**changes)
        self.assertEqual(v['verdict'], restore.FAILED, v)
        self.assertIn(reason, v['reasons'])

    def test_exact_consistent_is_verified(self):
        v = self.verdict()
        self.assertEqual((v['verdict'], v['reasons'], v['graph_state'], v['metrics']['cell_mismatch']),
                         (restore.VERIFIED, [], 'MATCH', 0))

    def test_service_success_alone_is_not_success(self):
        v = restore.judge(self.r, restore.Observation(service_returned=True, input_publishers=0))
        self.assertEqual(v['verdict'], restore.FAILED)
        self.assertEqual(sorted(v['reasons']), ['GRAPH_STATE_NOT_OBSERVED', 'NO_MAP_FROM_GRAPH'])

    def test_process_and_log_failures_even_with_matching_map(self):
        self.expect_failed('SERVICE_NO_RESPONSE', service_returned=False)
        self.expect_failed('SLAM_EXITED', returncode=-6)
        self.expect_failed('SLAM_EXITED', returncode=0)
        self.expect_failed('LOAD_ERROR_LOGGED', log_lines=['[ERROR] serialization::Read: Failed to read file: x'])
        self.expect_failed('LOAD_ERROR_LOGGED', log_lines=["terminate called after throwing an instance of 'karto::Exception'"])
        self.expect_failed('ERROR_LOGGED', log_lines=['[ERROR] something else'])
        self.expect_failed('SENSOR_INPUT_NOT_EXCLUDED', input_publishers=1)
        self.expect_failed('SENSOR_INPUT_NOT_EXCLUDED', input_publishers=None)

    def test_frame_resolution_size_origin_cells(self):
        g = self.observation(self.r).grid
        self.expect_failed('FRAME_MISMATCH', grid=grid_with(g, frame_id='odom'))
        self.expect_failed('RESOLUTION_MISMATCH', grid=grid_with(g, resolution=0.0501))
        self.expect_failed('ORIGIN_MISMATCH', grid=grid_with(g, origin=(g.origin[0] + 0.02, g.origin[1], 0.0)))
        self.expect_failed('ROTATED_ORIGIN_UNSUPPORTED', grid=grid_with(g, origin=(g.origin[0], g.origin[1], 0.01)))
        wider = np.full((g.height, g.width + 1), -1, dtype=np.int8)
        wider[:, :g.width] = np.frombuffer(g.data, dtype=np.int8).reshape(g.height, g.width)
        self.expect_failed('SIZE_MISMATCH', grid=grid_with(g, width=g.width + 1, data=wider.tobytes()))
        one = bytearray(g.data)
        one[g.width * 10 + 10] = 100
        self.expect_failed('CELL_MISMATCH', grid=grid_with(g, data=bytes(one)))

    def test_graph_state(self):
        self.expect_failed('GRAPH_STATE_NOT_OBSERVED', graph=None)
        self.expect_failed('GRAPH_NODE_COUNT_MISMATCH', graph=snapshot(9))
        self.expect_failed('GRAPH_NODE_COUNT_MISMATCH', graph=snapshot(11))
        self.expect_failed('GRAPH_EDGE_COUNT_MISMATCH', graph=snapshot(10, edges=20))
        self.expect_failed('GRAPH_NODE_ID_MISMATCH', graph=snapshot(10, first_id=2))
        self.expect_failed('GRAPH_NODE_POSITION_MISMATCH', graph=snapshot(10, shift=0.06))
        self.assertEqual(self.verdict(graph=snapshot(10, shift=0.04))['verdict'], restore.VERIFIED)

    def test_missing_graph_record_never_verified(self):
        for kwargs in ({'graph': False}, {'before': None}):          # 두 경우 모두 대기 없이 '기록 없음'
            v = self.verdict(self.report(self.make(**kwargs)))
            self.assertEqual((v['verdict'], v['graph_state']), (restore.STATE_UNVERIFIED, 'UNVERIFIED'))

    def test_inconsistent_bounds_unverified(self):
        r = self.report(self.make(snapshot(12), snapshot(10)))
        self.assertEqual(self.verdict(r)['verdict'], restore.STATE_UNVERIFIED)

    def test_growing_graph_is_review_only(self):
        r = self.report(self.make(snapshot(10), snapshot(12)))
        self.assertEqual(r.manifest['consistency']['level'], 'CONSISTENT')
        v = self.verdict(r)
        self.assertEqual((v['verdict'], v['graph_state']), (restore.REVIEW, 'COUNT_WITHIN_BOUNDS'))

    def test_skewed_and_unknown_motion_never_verified(self):
        r = self.report(self.make(moving=True))
        self.assertEqual(r.manifest['consistency']['level'], 'TIME_SKEWED')
        self.assertEqual(self.verdict(r)['verdict'], restore.REVIEW)
        self.saver.pose = None
        fixture = GraphFixture(self.saver, snapshot(10), snapshot(10))
        self.cp.graph = fixture.obs
        fixture.arm()
        r = self.report(self.good())
        self.assertEqual(r.manifest['consistency']['level'], 'UNKNOWN_MOTION')
        self.assertEqual(self.verdict(r)['verdict'], restore.REVIEW)

    def test_skewed_thresholds(self):
        r = self.report(self.make(moving=True))
        g = self.observation(r).grid
        a = np.frombuffer(g.data, dtype=np.int8).reshape(g.height, g.width).copy()
        grown = np.full((g.height + 4, g.width + 6), -1, dtype=np.int8)
        grown[2:-2, 3:-3] = a
        origin = (g.origin[0] - 3 * g.resolution, g.origin[1] - 2 * g.resolution, 0.0)
        bigger = grid_with(g, width=g.width + 6, height=g.height + 4, origin=origin, data=grown.tobytes())
        v = self.verdict(r, grid=bigger)                              # 원점·크기가 달라도 월드 좌표로 대조
        self.assertEqual((v['verdict'], v['metrics']['agreement']['same_fraction']), (restore.REVIEW, 1.0), v)
        wrong = a.copy()
        wrong[3:8, 3:20] = 100
        v = self.verdict(r, grid=grid_with(g, data=wrong.tobytes()))
        self.assertIn('CELL_AGREEMENT_LOW', v['reasons'])
        lost = a.copy()
        lost[g.height // 2:] = -1
        v = self.verdict(r, grid=grid_with(g, data=lost.tobytes()))
        self.assertIn('COVERAGE_LOW', v['reasons'])
        occupied_gone = np.where(a == 100, 0, a).astype(np.int8)
        self.assertIn('CELL_AGREEMENT_LOW', self.verdict(r, grid=grid_with(g, data=occupied_gone.tobytes()))['reasons'])


class LocalizationAndUsageTest(_Restore):
    def evidence(self, *hints):
        e = core.LocalizationEvidence()
        e.observe(SESSION, list(hints), 1.0)
        return e

    def note(self, r, verdict, overrides=()):
        return restore.write_annotation(r, verdict, 'op1', '검토 기록', write_json, overrides)

    def test_default_unassessed(self):
        r = self.report(self.make(evidence=self.evidence()))
        s = restore.localization_status(r)
        self.assertEqual((s['status'], s['reasons']), ('UNASSESSED', ['NO_OPERATOR_REVIEW']))
        r = self.report(self.make())
        self.assertEqual(restore.localization_status(r)['reasons'], ['NO_EVIDENCE_RECORDED'])

    def test_hints_need_covering_review(self):
        r = self.report(self.make(evidence=self.evidence('A:STALL', 'B:ICP_DEGRADED')))
        self.assertEqual(restore.localization_status(r)['status'], 'SUSPECT')
        self.note(r, 'REVIEWED_OK', ('A:STALL',))
        self.assertEqual(restore.localization_status(r)['status'], 'SUSPECT')
        self.note(r, 'REVIEWED_OK', ('A:STALL', 'B:ICP_DEGRADED'))
        self.assertEqual(restore.localization_status(r)['status'], 'OPERATOR_REVIEWED_OK')
        self.note(r, 'SUSPECT')
        self.assertEqual(restore.localization_status(r)['status'], 'SUSPECT')
        self.note(r, 'REVIEWED_OK', ('A:STALL', 'B:ICP_DEGRADED'))     # 뒤의 정상 주석이 의심을 지우지 못한다
        self.assertEqual(restore.localization_status(r)['status'], 'SUSPECT')

    def test_annotation_binding_and_unreadable(self):
        a, b = self.report(self.make()), self.report(self.make())
        path = self.note(a, 'REVIEWED_OK')
        shutil.copyfile(path, path.parent / (Path(b.checkpoint).name + '__copied.json'))
        s = restore.localization_status(b)
        self.assertEqual((s['status'], len(s['ignored_annotations'])), ('UNASSESSED', 1))
        (path.parent / (Path(b.checkpoint).name + '__broken.json')).write_text('{')
        self.assertEqual(restore.localization_status(b)['status'], 'SUSPECT')
        self.assertEqual(restore.localization_status(a)['status'], 'OPERATOR_REVIEWED_OK')
        core.CheckpointStore.verify(Path(a.checkpoint))

    def test_annotation_requirements(self):
        d = self.make()
        r = self.report(d)
        for args in (('MAYBE', 'op', 'n'), ('SUSPECT', ' ', 'n'), ('SUSPECT', 'op', '')):
            with self.assertRaises(restore.RestoreError):
                restore.write_annotation(r, *args, write_json)
        flip_byte(d / 'manifest.json', 5)
        with self.assertRaises(restore.RestoreError):
            self.note(self.report(d), 'REVIEWED_OK')

    def test_usage_matrix(self):
        good = self.report(self.make())
        d = self.make()
        flip_byte(d / 'graph.data')
        pgm_only = self.report(d)
        loc = lambda s: {'status': s}
        u = restore.usage(pgm_only, None, loc('UNASSESSED'))
        self.assertEqual((u['view_map'], u['saved_map_navigation'], u['mapping_resume']), ('ALLOWED', 'REVIEW_REQUIRED', 'BLOCKED'))
        self.assertIn('PGM_YAML_ONLY', u['notes'])
        ok = {'verdict': restore.VERIFIED}
        self.assertEqual(restore.usage(good, ok, loc('UNASSESSED'))['mapping_resume'], 'REVIEW_REQUIRED')
        u = restore.usage(good, ok, loc('OPERATOR_REVIEWED_OK'))
        self.assertEqual((u['saved_map_navigation'], u['mapping_resume']),
                         ('CANDIDATE_OPERATOR_STEPS_REQUIRED', 'CANDIDATE_PROCEDURE_NOT_VERIFIED'))
        u = restore.usage(good, ok, loc('SUSPECT'))
        self.assertEqual((u['view_map'], u['saved_map_navigation'], u['mapping_resume']), ('ALLOWED', 'BLOCKED', 'BLOCKED'))
        self.assertEqual(restore.usage(good, None, loc('OPERATOR_REVIEWED_OK'))['mapping_resume'], 'BLOCKED')
        for verdict in (restore.FAILED, restore.NOT_ATTEMPTED, restore.STATE_UNVERIFIED):
            self.assertEqual(restore.usage(good, {'verdict': verdict}, loc('OPERATOR_REVIEWED_OK'))['mapping_resume'], 'BLOCKED')
        self.assertEqual(restore.usage(good, {'verdict': restore.REVIEW}, loc('OPERATOR_REVIEWED_OK'))['mapping_resume'],
                         'REVIEW_REQUIRED')
        for report in (good, pgm_only):
            for verdict in (None, restore.VERIFIED, restore.REVIEW, restore.FAILED):
                for s in ('SUSPECT', 'UNASSESSED', 'OPERATOR_REVIEWED_OK'):
                    u = restore.usage(report, verdict and {'verdict': verdict}, loc(s))
                    self.assertEqual((u['auto_load'], u['auto_arm'], u['auto_mission_resume']), (False, False, False))
                    self.assertEqual(u['mapping_continuation_procedure'], 'NOT_VERIFIED')


class IsolationTest(unittest.TestCase):
    NET = 'Inter-| Receive\n face |bytes\n    lo: 0 0\n'
    MNT = '30 1 0:25 / /dev/shm rw shared:3 - tmpfs tmpfs rw\n90 30 0:50 / /dev/shm rw - tmpfs d5-restore-shm rw,size=1g\n'
    ENV = {'ROS_DOMAIN_ID': '231', 'ROS_LOCALHOST_ONLY': '1'}

    def test_good(self):
        self.assertEqual(restore.isolation_problems(self.NET, self.MNT, self.ENV), [])

    def test_each_condition(self):
        p = restore.isolation_problems
        self.assertTrue(p(self.NET + '  wlan0: 1 1\n', self.MNT, self.ENV)[0].startswith('NETWORK_NOT_ISOLATED'))
        self.assertTrue(p('', self.MNT, self.ENV)[0].startswith('NETWORK_NOT_ISOLATED'))
        self.assertIn('SHM_NOT_PRIVATE', p(self.NET, self.MNT.splitlines()[0], self.ENV))
        self.assertIn('SHM_NOT_PRIVATE', p(self.NET, '\n'.join(reversed(self.MNT.splitlines())), self.ENV))
        self.assertIn('SHM_NOT_PRIVATE', p(self.NET, '', self.ENV))
        for env, code in (({'ROS_DOMAIN_ID': '0'}, 'DOMAIN_NOT_RESTORE_DEDICATED'), ({'ROS_LOCALHOST_ONLY': '0'}, 'LOCALHOST_ONLY_NOT_SET'),
                          ({'ROS_DISCOVERY_SERVER': 'x'}, 'FORBIDDEN_ENV:ROS_DISCOVERY_SERVER'),
                          ({'FASTRTPS_DEFAULT_PROFILES_FILE': 'x'}, 'FORBIDDEN_ENV:FASTRTPS_DEFAULT_PROFILES_FILE'),
                          ({'ROS_SECURITY_ENABLE': 'true'}, 'FORBIDDEN_ENV:ROS_SECURITY_ENABLE')):
            self.assertIn(code, p(self.NET, self.MNT, dict(self.ENV, **env)))

    def test_foreign_graph(self):
        me = ('d5_restore_verify', '/d5_restore')
        self.assertEqual(restore.foreign_graph_problems([me], False, *me), [])
        self.assertTrue(restore.foreign_graph_problems([me, ('slam_toolbox', '/')], False, *me))
        self.assertEqual(restore.foreign_graph_problems([me], True, *me), ['FOREIGN_DESERIALIZE_SERVER'])

    def test_slam_params_and_command(self):
        src = {'slam_toolbox': {'ros__parameters': {'resolution': 0.05, 'scan_topic': '/scan_nav', 'mode': 'localization',
                                                    'map_file_name': '/x', 'map_start_pose': [0, 0, 0], 'use_sim_time': True}}}
        out = restore.restore_slam_params(src)['/**']['ros__parameters']
        self.assertEqual((out['resolution'], out['scan_topic'], out['mode'], out['use_sim_time'], out['use_map_saver']),
                         (0.05, '/d5_restore/no_scan', 'mapping', False, False))
        self.assertFalse({'map_file_name', 'map_start_pose', 'map_start_at_dock'} & set(out))
        self.assertEqual(src['slam_toolbox']['ros__parameters']['scan_topic'], '/scan_nav')
        cmd = restore.restore_slam_command('/bin/slam', '/p.yaml')
        for remap in ('__ns:=/d5_restore', '/tf:=/d5_restore/tf', '/tf_static:=/d5_restore/tf_static', '/map:=/d5_restore/map'):
            self.assertIn(remap, cmd)


class ToolAndSurfaceTest(_Restore):
    TOOL = str(CAND / 'central/map_restore_tool.py')

    def run_tool(self, *args, prelude=None):
        if prelude is None:
            cmd = [sys.executable, '-s', '-B', self.TOOL, *args]
        else:
            cmd = [sys.executable, '-s', '-B', '-c', prelude, *args]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        return r.returncode, r.stdout, r.stderr

    def test_check_and_survey_cli(self):
        d = self.make()
        rc, out, err = self.run_tool('check', str(self.root), str(d))
        self.assertEqual(rc, 0, out + err)
        self.assertEqual(json.loads(out)['usage']['mapping_resume'], 'BLOCKED')
        flip_byte(d / 'graph.data')
        reports = self.work()
        rc, out, _ = self.run_tool('check', str(self.root), str(d), '--report-dir', str(reports))
        self.assertEqual((rc, json.loads(out)['static']['status']['data'], len(list(reports.iterdir()))), (2, 'HASH_MISMATCH', 1))
        self.assertEqual(self.run_tool('survey', str(self.root))[0], 0)
        missing = self.root / 'nope'
        self.assertEqual(self.run_tool('survey', str(missing))[0], 4)
        self.assertFalse(missing.exists())

    def test_restore_refuses_without_isolation(self):
        """이 시험은 격리하지 않은 프로세스에서 실행한다: 도구는 ROS를 불러오기 전에 종료 코드 3으로 끝나야 한다."""
        d = self.make()
        # rclpy를 None으로 막아 두어, 도구에 결함이 있어도 이 시험이 실제 ROS 노드를 만들 수 없게 한다(막힌 import는 종료 코드 4).
        prelude = ('import sys, runpy\nsys.modules["rclpy"] = None\nsys.argv = [%r] + sys.argv[1:]\n'
                   'runpy.run_path(%r, run_name="__main__")\n') % (self.TOOL, self.TOOL)
        work = self.work()
        rc, out, err = self.run_tool('restore', str(self.root), str(d), '--work-dir', str(work), '--report-dir', str(self.work()),
                                     '--slam-params', '/nonexistent', prelude=prelude)
        self.assertEqual((rc, json.loads(out)['reason']), (3, 'ISOLATION_REQUIRED'), out + err)
        self.assertEqual(list(work.iterdir()), [])

    def test_restore_with_damaged_files_never_imports_ros(self):
        d = self.make()
        flip_byte(d / 'graph.posegraph')
        params = self.work() / 'p.yaml'
        params.write_text('slam_toolbox: {ros__parameters: {}}\n')
        prelude = ('import sys\nsys.modules["rclpy"] = None\nsys.path.insert(0, %r)\nimport map_restore_tool as t\n'
                   't.isolation_now = lambda: []\nsys.exit(t.main(sys.argv[1:]))\n') % str(CAND / 'central')
        work = self.work()
        rc, out, err = self.run_tool('restore', str(self.root), str(d), '--work-dir', str(work), '--report-dir', str(self.work()),
                                     '--slam-params', str(params), prelude=prelude)
        payload = json.loads(out)
        self.assertEqual((rc, payload['graph_restore']['verdict'], payload['usage']['mapping_resume'], payload['usage']['view_map']),
                         (2, restore.NOT_ATTEMPTED, 'BLOCKED', 'ALLOWED'), out + err)
        self.assertEqual(list(work.iterdir()), [])

    def test_no_motion_surface_and_no_deletes(self):
        for name in ('map_restore_core.py', 'map_restore_node.py', 'map_restore_tool.py'):
            src = (CAND / 'central' / name).read_text()
            calls = [ast.unparse(n.func) for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call)]
            for c in calls:
                self.assertFalse(c.endswith(('create_publisher', 'create_service', 'ActionClient', 'send_goal_async')), (name, c))
                self.assertFalse(c.endswith(('rmtree', 'os.remove', 'unlink', 'rmdir', 'shutil.move', '.rename', 'os.replace',
                                             'truncate')), (name, c))
            for word in ('cmd_vel', '/d5/', 'explore/resume', 'navigate_to_pose', 'reset_latch', 'slam_toolbox/serialize_map'):
                self.assertNotIn(word, src, (name, word))
        tree = ast.parse((CAND / 'central/map_restore_node.py').read_text())
        clients = [ast.unparse(n.args[1]) for n in ast.walk(tree)
                   if isinstance(n, ast.Call) and ast.unparse(n.func).endswith('create_client')]
        self.assertEqual(clients, ["'slam_toolbox/deserialize_map'"])
        subs = [ast.unparse(n.args[1]) for n in ast.walk(tree)
                if isinstance(n, ast.Call) and ast.unparse(n.func).endswith('create_subscription')]
        self.assertEqual(sorted(subs), ["'map'", "'slam_toolbox/graph_visualization'"])


if __name__ == '__main__':
    unittest.main(verbosity=2)
