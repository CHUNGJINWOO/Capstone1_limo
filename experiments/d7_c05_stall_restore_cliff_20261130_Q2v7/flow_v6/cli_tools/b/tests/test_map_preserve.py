#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 지도 보존·비상 저장·복구 보호의 단위 시험. ROS·서버·실차 없음(가짜 세션).

실행: TMPDIR=<임시 폴더> python3 -B test_map_preserve.py [-v]
  (패치를 얹지 않은 작업 폴더에서는 CENTRAL_BASE=<map_resume_verify_scan.py가 있는 candidate/central>을 함께 준다)
  CENTRAL_BASE의 모듈은 임시 폴더에 복사해서 읽는다(원본 폴더에 아무것도 쓰지 않는다).
  FIELD_RECORDS=<field_central 폴더>를 주면 실차 net_status 기록을 **읽기 전용**으로 감시 판정에 넣어 본다(없으면 건너뜀).
임시 폴더는 지우지 않는다.
가짜 세션이 대신하는 것: TF·스캔·map_saver·serialize·게이트 상태. 따라서 이 시험의 통과는 ROS 동작의 확인이 아니다.
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'candidate' / 'central').is_dir())    # 실행 사본에서는 integ/tests_map 위치
NEW = ROOT / 'candidate' / 'central'
BASE = Path(os.environ.get('CENTRAL_BASE') or NEW)
STAGE = Path(tempfile.mkdtemp(prefix='stage_central_'))
for name in ('map_resume_verify_scan.py', 'map_resume_check.py', 'map_restore_core.py', 'map_checkpoint_core.py'):
    shutil.copyfile(BASE / name, STAGE / name)
for name in ('map_field_restore.py', 'map_preserve_core.py'):
    shutil.copyfile(NEW / name, STAGE / name)
sys.path.insert(0, str(STAGE))
import map_field_restore as tool                                     # noqa: E402
import map_preserve_core as pc                                       # noqa: E402

IDLE_GATE = {'armed': False, 'arm_pending': False, 'mapping': 'STOPPED', 'state': 'IDLE', 'active': None,
             'localization': {'ok': True, 'reason': None}}


def tmp(prefix='t_'):
    return Path(tempfile.mkdtemp(prefix=prefix))


def write_candidate(folder: Path, legacy=False):
    folder.mkdir(parents=True)
    for f in pc.FILES:
        (folder / f).write_bytes(b'data-' + f.encode())
    (folder / 'before.json').write_text('{}')
    state = {'pose': [0.0, 0.0, 0.0], 'sha256': {f: pc.sha256(folder / f) for f in pc.FILES}}
    if not legacy:
        state['map_class'] = pc.CLASS_CANDIDATE
    (folder / 'state.json').write_text(json.dumps(state))
    return folder


class Fake:
    """map_field_restore.Session의 대역. fail에 이름을 넣으면 그 단계가 실패한다."""

    def __init__(self, fail=(), gates=None, publishers=1, slam=True, map_seen=True):
        self.fail = dict(fail) if isinstance(fail, dict) else {k: None for k in fail}
        self.gates = list(gates) if gates is not None else [IDLE_GATE]
        self.publishers, self.slam, self.map_seen = publishers, slam, map_seen
        self.calls = []

    def _step(self, name):
        self.calls.append(name)
        if name in self.fail:
            exc = self.fail[name] or tool.Fail(name.upper() + '_FAILED')
            raise exc

    def still_pose(self):
        self._step('still_pose')
        return (1.0, 2.0, 0.1)

    def pose(self, timeout=10.0):
        self.calls.append('pose')
        return (1.0, 2.0, 0.1)

    def save_raster(self, folder):
        self._step('raster')
        (folder / 'map.pgm').write_bytes(b'P5 1 1 255 x')
        (folder / 'map.yaml').write_text('image: map.pgm\n')

    def serialize_to(self, folder):
        self._step('serialize')
        (folder / 'graph.posegraph').write_bytes(b'g' * 10)
        (folder / 'graph.data').write_bytes(b'd' * 10)

    def scan_to(self, path):
        self._step('scan')
        path.write_text('scan\n')

    def gate_status(self, timeout=5.0):
        self.calls.append('gate')
        g = self.gates.pop(0) if len(self.gates) > 1 else self.gates[0]
        return g, self.publishers

    def watch_map(self):
        self.calls.append('watch_map')

    def slam_present(self):
        return self.slam

    def spin_until(self, cond, timeout):
        if not cond():
            time.sleep(min(timeout, 0.05))
        return bool(cond())

    def call(self, srv, name, req, timeout):
        self.calls.append('call ' + name)
        client = types.SimpleNamespace(service_is_ready=lambda: 'slam_gone' not in self.fail)
        return client, None


def net(t, ok=True, latched=None, connected=True, reason='OK'):
    return {'t_mono': t, 'adapter': {'connected': connected, 'block': None if ok else 'CLOCK_' + reason, 'epoch': 3,
            'clock_sync': {'ok': ok, 'reason': reason, 'net_latched': latched, 'hb': {'central_session_id': 'S1'}}}}


class Classify(unittest.TestCase):
    def test_candidate_and_legacy(self):
        d = tmp()
        self.assertEqual(pc.classify(write_candidate(d / 'a'))[0], pc.CLASS_CANDIDATE)
        self.assertEqual(pc.classify(write_candidate(d / 'b', legacy=True))[0], pc.CLASS_CANDIDATE)

    def test_marker_and_name_override_state_json(self):
        d = tmp()
        a = write_candidate(d / 'a')
        (a / pc.EMERGENCY_MARKER).write_text('{}')
        b = write_candidate(d / (pc.EMERGENCY_PREFIX + 'x'))
        c = write_candidate(d / 'c')
        (c / pc.INCOMPLETE_MARKER).write_text('{}')
        self.assertEqual(pc.classify(a)[0], pc.CLASS_EMERGENCY)
        self.assertEqual(pc.classify(b), (pc.CLASS_EMERGENCY, 'EMERGENCY_NAME'))
        self.assertEqual(pc.classify(c)[0], pc.CLASS_INCOMPLETE)

    def test_incomplete_and_unknown(self):
        d = tmp()
        a = write_candidate(d / 'a')
        (a / 'before.json').rename(a / 'before.moved')
        b = write_candidate(d / 'b')
        (b / 'graph.data').write_bytes(b'')
        c = write_candidate(d / 'c')
        (c / 'state.json').write_text('{broken')
        e = write_candidate(d / 'e')
        (e / 'state.json').write_text(json.dumps({'map_class': 'OTHER', 'pose': [], 'sha256': {}}))
        (d / 'empty').mkdir()
        for folder in (a, b, c):
            self.assertEqual(pc.classify(folder)[0], pc.CLASS_INCOMPLETE, folder)
        for folder in (e, d / 'empty', d / 'none'):
            self.assertEqual(pc.classify(folder)[0], pc.CLASS_UNKNOWN, folder)

    def test_checkpoint_is_not_restore_input(self):
        c = write_candidate(tmp() / 'ckpt_000001')
        (c / 'manifest.json').write_text('{}')
        self.assertEqual(pc.classify(c), (pc.CLASS_UNKNOWN, 'CHECKPOINT_NOT_RESTORE_INPUT'))

    def test_cli_exit_code(self):
        d = tmp()
        a = write_candidate(d / 'a')
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tool.main(['classify', str(a)]), 0)
            (a / pc.EMERGENCY_MARKER).write_text('{}')
            self.assertEqual(tool.main(['classify', str(a)]), 1)
        self.assertIn('MAP_CLASS UNVERIFIED_EMERGENCY', out.getvalue())


class Gate(unittest.TestCase):
    def test_only_quiet_gate_passes(self):
        self.assertIsNone(pc.restore_gate_problem(IDLE_GATE, 1))
        self.assertIsNone(pc.restore_gate_problem(dict(IDLE_GATE, mapping='IDLE'), 1))
        cases = [(IDLE_GATE, 0), (IDLE_GATE, 2), (None, 1), ({}, 1), (dict(IDLE_GATE, armed=True), 1),
                 (dict(IDLE_GATE, arm_pending=True), 1), (dict(IDLE_GATE, mapping='RUNNING'), 1),
                 (dict(IDLE_GATE, mapping='PAUSED'), 1), (dict(IDLE_GATE, mapping='STOP_REQUESTED'), 1),
                 (dict(IDLE_GATE, state='CANCEL_UNCONFIRMED'), 1), (dict(IDLE_GATE, active={'request_id': 'x'}), 1)]
        for status, publishers in cases:
            self.assertIsNotNone(pc.restore_gate_problem(status, publishers), (status, publishers))


class Detector(unittest.TestCase):
    def test_latch_once_then_rearm(self):
        d = pc.IncidentDetector()
        self.assertIsNone(d.feed(net(100), 100, True))
        self.assertEqual(d.feed(net(101, ok=False, latched='X', connected=False), 101, True), 'CLOCK_LATCHED:X')
        for t in range(102, 140):
            self.assertIsNone(d.feed(net(t, ok=False, latched='X', connected=False), t, True))
        self.assertEqual(d.last_good, 100)
        for t in range(140, 152):                       # 정상 11 s → 다시 감시
            self.assertIsNone(d.feed(net(t), t, True))
        self.assertTrue(d.armed)

    def test_latch_reported_even_before_rearm(self):
        d = pc.IncidentDetector()
        d.feed(net(1), 1, True)
        self.assertIsNotNone(d.feed(net(2, ok=False), 6, True) or d.feed(net(10, ok=False), 10, True))
        d.feed(net(11), 11, True)                       # 짧은 정상(10 s 미만)
        self.assertFalse(d.armed)
        self.assertEqual(d.feed(net(12, ok=False, latched='X'), 12, True), 'CLOCK_LATCHED:X')
        self.assertIsNone(d.feed(net(13, ok=False, latched='X'), 13, True))
        d.feed(net(14), 14, True)                       # 래치가 풀린 정상 기록 → 다음 래치도 알린다
        self.assertEqual(d.feed(net(15, ok=False, latched='Y'), 15, True), 'CLOCK_LATCHED:Y')

    def test_failed_recovery_is_not_a_new_latch(self):
        def rec(r, state, outcome):
            r['adapter']['clock_sync']['recover'] = {'state': state, 'last_result': {'outcome': outcome}}
            return r
        d = pc.IncidentDetector()
        d.feed(net(1), 1, True)
        self.assertIsNotNone(d.feed(net(2, ok=False, latched='X'), 2, True))
        for t, state, outcome in ((3, 'WAIT_OK', None), (4, 'IDLE', 'FAILED')):
            d.feed(rec(net(t), state, outcome), t, True)
            self.assertIsNone(d.feed(net(t + 0.5, ok=False, latched='X'), t + 0.5, True))
        d.feed(rec(net(20), 'IDLE', 'SUCCEEDED'), 20, True)
        self.assertEqual(d.feed(net(21, ok=False, latched='Z'), 21, True), 'CLOCK_LATCHED:Z')

    def test_unproven_needs_hold(self):
        d = pc.IncidentDetector()
        d.feed(net(10), 10, True)
        bad = lambda t: d.feed(net(t, ok=False, connected=False, reason='STALE'), t, True)
        self.assertIsNone(bad(11))
        self.assertIsNone(bad(13))
        self.assertEqual(bad(14), 'INPUT_BLOCKED:STALE')

    def test_short_blip_ignored_and_short_recovery_does_not_rearm(self):
        d = pc.IncidentDetector()
        self.assertIsNone(d.feed(net(1, ok=False), 1, True))
        self.assertIsNone(d.feed(net(2), 2, True))
        self.assertIsNone(d.feed(net(10, ok=False), 10, True))
        self.assertIsNotNone(d.feed(net(13.5, ok=False), 13.5, True))
        for t in (14, 15, 16):
            d.feed(net(t), t, True)
        self.assertIsNone(d.feed(net(17, ok=False), 17, True))
        self.assertIsNone(d.feed(net(30, ok=False), 30, True))

    def test_stale_and_missing(self):
        d = pc.IncidentDetector()
        d.feed(net(10), 10, True)
        self.assertEqual(d.feed(net(10), 16, True), 'NET_STATUS_STALE')
        self.assertEqual(pc.IncidentDetector().feed(None, 5, True), 'NET_STATUS_STALE')

    def test_no_map_no_incident_until_map(self):
        d = pc.IncidentDetector()
        self.assertIsNone(d.feed(net(1, ok=False, latched='X'), 1, False))
        self.assertEqual(d.feed(net(2, ok=False, latched='X'), 2, True), 'CLOCK_LATCHED:X')

    def test_last_record_skips_partial_line(self):
        p = tmp() / 'n.jsonl'
        p.write_text(json.dumps(net(1)) + '\n' + json.dumps(net(2)) + '\n{"t_mono": 3, "ada')
        self.assertEqual(pc.read_last_record(p)['t_mono'], 2)
        self.assertIsNone(pc.read_last_record(p.parent / 'absent'))


@unittest.skipUnless(os.environ.get('FIELD_RECORDS'), 'FIELD_RECORDS 없음: 실차 기록 재생은 하지 않음')
class FieldReplay(unittest.TestCase):
    """실차 net_status를 그대로 넣어 본다. SLAM은 정상 입력 뒤에만 지도를 만든다고 보고, 정상을 본 뒤에 지도를 본 것으로 둔다.
    판정 시각은 기록의 t_mono, 5 s 넘는 공백은 사이를 채운다."""

    @staticmethod
    def replay(path):
        d, events, prev = pc.IncidentDetector(), [], None
        with open(path, errors='replace') as f:
            lines = f.readlines()
        for line in lines:
            try:
                r = json.loads(line)
                t = float(r['t_mono'])
            except (ValueError, KeyError, TypeError):
                continue
            if prev is not None and t - prev[0] > d.stale + 1:
                why = d.feed(prev[1], prev[0] + d.stale + 0.5, d.last_good is not None)
                if why:
                    events.append((round(prev[0], 1), why))
            healthy_before = d.last_good is not None
            why = d.feed(r, t, healthy_before)
            if why:
                events.append((round(t, 1), why))
            prev = (t, r)
        return events

    def test_replay(self):
        found = sorted(Path(os.environ['FIELD_RECORDS']).glob('*/net_status.jsonl'))
        self.assertTrue(found, '입력 파일이 없으면 통과로 치지 않는다')
        results = {p.parent.name: self.replay(p) for p in found}
        for name, events in results.items():
            print('\n  replay %s: %d건 %s' % (name, len(events), events[:8]))
        for name in ('1130_174331', '1130_180901'):
            if name in results:
                self.assertTrue(any(w.startswith('CLOCK_LATCHED:') for _, w in results[name]), name)
        for name in ('1130_190834',):                    # 한 번도 정상이 아니었던 기록: 보존할 지도가 없다
            if name in results:
                self.assertEqual(results[name], [])


class Continuity(unittest.TestCase):
    @staticmethod
    def snap(pid=10, start=100, width=40, origin=(0.0, 0.0, 0.0), cells=None, res=0.05):
        data = cells if cells is not None else [0 if (i % width) < 20 else -1 for i in range(width * 20)]
        return {'slam_processes': [{'pid': pid, 'starttime': start}],
                'map': pc.grid_record(width, len(data) // width, res, origin, data)}

    def verdict(self, a, b):
        return pc.continuity(a, b)['verdict']

    def test_same_even_when_map_grows_and_origin_shifts(self):
        self.assertEqual(self.verdict(self.snap(), self.snap()), 'SAME')
        grown = [-1] * (50 * 25)
        for row in range(20):
            for col in range(20):
                grown[(row + 5) * 50 + col + 10] = 0
        self.assertEqual(self.verdict(self.snap(), self.snap(width=50, origin=(-0.5, -0.25, 0.0), cells=grown)), 'SAME')

    def test_changed(self):
        self.assertEqual(self.verdict(self.snap(), self.snap(start=101)), 'CHANGED')        # SLAM 재시작
        self.assertEqual(self.verdict(self.snap(), self.snap(cells=[-1] * 800)), 'CHANGED')  # 지도 사라짐
        self.assertEqual(self.verdict(self.snap(), self.snap(origin=(1.0, 0.0, 0.0))), 'CHANGED')
        self.assertEqual(self.verdict(self.snap(), self.snap(res=0.1)), 'CHANGED')

    def test_unknown_is_not_same(self):
        a = self.snap()
        for b in ({}, {'slam_processes': [], 'map': a['map']}, {'slam_processes': a['slam_processes'], 'map': None},
                  dict(a, slam_processes=a['slam_processes'] * 2)):
            self.assertEqual(self.verdict(a, b), 'UNKNOWN', b)

    def test_cli_and_process_listing(self):
        d = tmp()
        (d / 'a.json').write_text(json.dumps(self.snap()))
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tool.main(['continuity', str(d / 'a.json'), str(d / 'a.json')]), 0)
            self.assertEqual(tool.main(['continuity', str(d / 'a.json'), str(d / 'none')]), 1)
        self.assertIn('MAP_CONTINUITY SAME', out.getvalue())
        me = Path(sys.executable).name.encode()
        self.assertIn(os.getpid(), [p['pid'] for p in pc.slam_processes(pattern=me)])     # 양성 대조
        self.assertEqual(pc.slam_processes(pattern=b'no-such-process-name'), [])


class Save(unittest.TestCase):
    def setUp(self):
        self.original = tool.vt.verify
        tool.vt.verify = lambda *a, **k: {'scores': {'hit_fraction': 0.9}, 'pass': True, 'baseline_compare': {}}

    def tearDown(self):
        tool.vt.verify = self.original

    def test_ok_is_candidate(self):
        out = tmp() / 's'
        line = tool.save(Fake(), out)
        self.assertIn('SAVE_OK', line)
        self.assertEqual(pc.classify(out)[0], pc.CLASS_CANDIDATE)

    def test_any_failure_after_mkdir_is_marked(self):
        for fail in ({'raster': None}, {'serialize': None}, {'scan': None}, {'raster': KeyboardInterrupt()}):
            out = tmp() / 's'
            with self.assertRaises(BaseException):
                tool.save(Fake(fail=fail), out)
            self.assertEqual(pc.classify(out)[0], pc.CLASS_INCOMPLETE, fail)
            self.assertFalse((out / 'state.json').exists())

    def test_weak_baseline_not_candidate(self):
        tool.vt.verify = lambda *a, **k: {'scores': {'hit_fraction': 0.0}}
        out = tmp() / 's'
        with self.assertRaisesRegex(tool.Fail, 'BASELINE_WEAK'):
            tool.save(Fake(), out)
        self.assertEqual(pc.classify(out)[0], pc.CLASS_INCOMPLETE)

    def test_no_tf_leaves_nothing_and_points_to_emergency(self):
        out = tmp() / 's'
        with self.assertRaisesRegex(tool.Fail, 'emergency'):
            tool.save(Fake(fail={'still_pose': tool.Fail('NO_TF_MAP_BASE')}), out)
        self.assertFalse(out.exists())

    def test_reserved_name(self):
        with self.assertRaisesRegex(tool.Fail, 'OUT_NAME_RESERVED'):
            tool.save(Fake(), tmp() / (pc.EMERGENCY_PREFIX + 'a'))


class Emergency(unittest.TestCase):
    def only(self, parent):
        found = list(parent.iterdir())
        self.assertEqual(len(found), 1)
        return found[0], json.loads((found[0] / pc.EMERGENCY_MARKER).read_text())

    def test_complete_but_never_usable(self):
        parent = tmp()
        status = parent.parent / (parent.name + '.jsonl')
        status.write_text(json.dumps(net(7, ok=False, latched='CLOCK_OFFSET', connected=False)) + '\n')
        code, line = tool.emergency(Fake(), parent, 'test', status, None, 5.0)
        self.assertEqual(code, 0)
        self.assertTrue(line.startswith('EMERGENCY_SAVED '), line)
        folder, meta = self.only(parent)
        self.assertEqual(pc.classify(folder)[0], pc.CLASS_EMERGENCY)
        self.assertEqual((meta['restore_allowed'], meta['driving_allowed'], meta['tf_verified'], meta['complete']),
                         (False, False, False, True))
        self.assertEqual(meta['clock']['latched'], 'CLOCK_OFFSET')
        self.assertEqual(meta['clock']['central_session_id'], 'S1')
        self.assertGreater(meta['clock']['status_age_s'], 0)
        self.assertEqual(meta['sensor_continuity']['last_healthy_status_t_mono'], 5.0)
        self.assertFalse((folder / 'state.json').exists())

    def test_partial_and_fail(self):
        for fail, tag in (({'serialize': None}, 'EMERGENCY_PARTIAL'), ({'raster': None}, 'EMERGENCY_PARTIAL'),
                          ({'raster': None, 'serialize': None}, 'EMERGENCY_FAIL')):
            parent = tmp()
            s = Fake(fail=fail)
            code, line = tool.emergency(s, parent, 'test')
            self.assertEqual(code, 1)
            self.assertTrue(line.startswith(tag + ' '), line)
            self.assertEqual({'serialize', 'raster'} & set(s.calls), {'serialize', 'raster'})   # 둘 다 시도
            folder, meta = self.only(parent)
            self.assertFalse(meta['complete'])
            self.assertEqual(pc.classify(folder)[0], pc.CLASS_EMERGENCY)
            self.assertNotIn('still_pose', s.calls)                                           # TF를 요구하지 않는다

    def test_interrupted_keeps_marker(self):
        parent = tmp()
        with self.assertRaises(KeyboardInterrupt):
            tool.emergency(Fake(fail={'raster': KeyboardInterrupt()}), parent, 'test')
        folder, meta = self.only(parent)
        self.assertFalse(meta['complete'])
        self.assertEqual(pc.classify(folder)[0], pc.CLASS_EMERGENCY)

    def test_never_overwrites(self):
        parent = tmp()
        for _ in range(3):
            tool.emergency(Fake(), parent, 'again')
        self.assertEqual(len(list(parent.iterdir())), 3)


class Watch(unittest.TestCase):
    def run_watch(self, s, record_factory, **kw):
        d = tmp()
        status, parent, lines = d / 'net_status.jsonl', d / 'preserve', []
        status.write_text(json.dumps(record_factory(time.monotonic())) + '\n')
        end = tool.watch(s, parent, status, None, poll_s=0.05, log=lines.append, **kw)
        return end, parent, lines

    def test_latched_saves_once(self):
        end, parent, lines = self.run_watch(Fake(), lambda t: net(t, ok=False, latched='X', connected=False), max_seconds=0.6)
        self.assertIn('TIME_LIMIT saved=1 EMERGENCY_SAVED', end)
        self.assertEqual(len(list(parent.iterdir())), 1)

    def test_save_error_does_not_end_watch(self):
        d = tmp()
        status = d / 'net_status.jsonl'
        status.write_text(json.dumps(net(time.monotonic(), ok=False, latched='X', connected=False)) + '\n')
        (d / 'file').write_text('not a directory')
        lines = []
        end = tool.watch(Fake(), d / 'file', status, None, poll_s=0.05, log=lines.append, max_seconds=0.4)
        self.assertIn('TIME_LIMIT', end)
        self.assertTrue(any(l.startswith('EMERGENCY_FAIL') for l in lines), lines)

    def test_healthy_saves_nothing(self):
        end, parent, _ = self.run_watch(Fake(), net, max_seconds=0.4)
        self.assertIn('saved=0', end)
        self.assertFalse(parent.exists())

    def test_slam_never_seen_is_not_slam_gone(self):
        end, _, _ = self.run_watch(Fake(slam=False, map_seen=False), net, gone_s=0.2, max_seconds=3)
        self.assertIn('SLAM_NOT_SEEN', end)


class Restore(unittest.TestCase):
    def setUp(self):
        fake_pose = lambda **k: k
        fake_srv = type('Srv', (), {'START_AT_GIVEN_POSE': 2})
        modules = {'geometry_msgs': {}, 'geometry_msgs.msg': {'Pose2D': fake_pose}, 'slam_toolbox': {},
                   'slam_toolbox.srv': {'DeserializePoseGraph': types.SimpleNamespace(Request=fake_srv)}}
        self.saved_modules = {n: sys.modules.get(n) for n in modules}
        for name, attrs in modules.items():
            m = types.ModuleType(name)
            m.__dict__.update(attrs)
            sys.modules[name] = m
        self.original = tool.vt.verify
        tool.vt.verify = lambda *a, **k: {'pass': True, 'baseline_compare': {}}

    def tearDown(self):
        tool.vt.verify = self.original
        for name, m in self.saved_modules.items():
            if m is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = m

    def attempt(self, s, src):
        work = tmp() / 'work'
        try:
            return tool.restore(s, src, work, 0.0), work
        except tool.Fail as exc:
            return str(exc), work

    def loads(self, s):
        return [c for c in s.calls if c.startswith('call ')]

    def test_pass_path(self):
        s = Fake()
        line, _ = self.attempt(s, write_candidate(tmp() / 'a'))
        self.assertTrue(line.startswith('RESTORE_PASS'), line)
        self.assertEqual(len(self.loads(s)), 1)

    def test_refuses_non_candidates_without_loading(self):
        d = tmp()
        emergency = write_candidate(d / (pc.EMERGENCY_PREFIX + '1'))
        real = tmp()
        tool.emergency(Fake(), real, 'x')
        incomplete = write_candidate(d / 'i')
        (incomplete / pc.INCOMPLETE_MARKER).write_text('{}')
        for src in (emergency, next(real.iterdir()), incomplete):
            s = Fake()
            line, work = self.attempt(s, src)
            self.assertIn('NOT_A_RESTORE_CANDIDATE', line)
            self.assertEqual((self.loads(s), work.exists()), ([], False))

    def test_refuses_before_load_when_gate_not_idle(self):
        src = write_candidate(tmp() / 'a')
        for kw in ({'gates': [dict(IDLE_GATE, armed=True)]}, {'gates': [dict(IDLE_GATE, mapping='RUNNING')]},
                   {'publishers': 2}, {'gates': [None]}):
            s = Fake(**kw)
            line, work = self.attempt(s, src)
            self.assertIn('GATE_NOT_IDLE_BEFORE', line)
            self.assertEqual((self.loads(s), work.exists()), ([], False), kw)

    def test_armed_during_restore_fails_after(self):
        s = Fake(gates=[IDLE_GATE, dict(IDLE_GATE, armed=True)])
        line, _ = self.attempt(s, write_candidate(tmp() / 'a'))
        self.assertIn('GATE_NOT_IDLE_AFTER', line)

    def test_tampered_file_refused(self):
        src = write_candidate(tmp() / 'a')
        (src / 'graph.data').write_bytes(b'changed')
        s = Fake()
        line, _ = self.attempt(s, src)
        self.assertIn('HASH_MISMATCH', line)
        self.assertEqual(self.loads(s), [])


if __name__ == '__main__':
    unittest.main()
