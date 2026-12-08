#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 탐색 상태 표시·증거 보존·순서 안내 스크립트의 단위 시험. ROS·서버·실차·SSH 없음.

실행: TMPDIR=<임시 폴더> python3 -B test_field_scripts.py [-v]   (임시 폴더는 지우지 않는다)
순서 스크립트 시험의 명령 실행은 가짜 함수다. 실제 CLI·Central에 대한 확인이 아니다.
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'candidate' / 'central').is_dir())    # 실행 사본에서는 integ/tests_map 위치
FIELD = ROOT / 'integ' / 'field'
sys.path.insert(0, str(FIELD))
import automap_sequence as seq                                       # noqa: E402
import collect_automap_evidence as ev                                # noqa: E402
import explore_status as ex                                          # noqa: E402


def tmp(prefix='f_'):
    return Path(tempfile.mkdtemp(prefix=prefix))


def quiet(fn, *a):
    with contextlib.redirect_stdout(io.StringIO()) as out:
        code = fn(*a)
    return code, out.getvalue()


class Explore(unittest.TestCase):
    def run_dir(self, gate, log):
        d = tmp()
        (d / 'gate_log.jsonl').write_text(''.join(json.dumps(g) + '\n' for g in gate))
        (d / 'launcher.log').write_text(''.join(l + '\n' for l in log))
        return d

    def verdict(self, gate, log, now):
        code, text = ex.report(self.run_dir(gate, log), now, 60.0)
        return code, text.splitlines()[-1].split()[1]

    def test_states(self):
        running = [{'t_mono': 10, 'type': 'mapping', 'state': 'RUNNING'},
                   {'t_mono': 20, 'request_id': 'frontier-1', 'outcome': 'SUCCEEDED', 'code': ''}]
        ok = ['[explore_node]: Exploration started.']
        self.assertEqual(self.verdict(running, ok, 30), (0, 'EXPLORING'))
        self.assertEqual(self.verdict(running, ok, 200), (1, 'NO_RECENT_FRONTIER'))
        stopped = ok + ['[explore_node]: FRONTIER_CANDIDATES_EXHAUSTED', '[explore_node]: Exploration stopped.']
        self.assertEqual(self.verdict(running, stopped, 30), (1, 'EXPLORER_STOPPED:FRONTIER_CANDIDATES_EXHAUSTED'))
        self.assertEqual(self.verdict(running, stopped + ['[explore_node]: Exploration resuming.'], 30), (0, 'EXPLORING'))
        paused = running + [{'t_mono': 25, 'type': 'mapping', 'state': 'PAUSED'}]
        self.assertEqual(self.verdict(paused, ok, 30), (0, 'NOT_RUNNING:PAUSED'))
        self.assertEqual(self.verdict([], [], 30), (2, 'NO_DATA'))

    def test_resume_resets_idle_clock(self):
        gate = [{'t_mono': 20, 'request_id': 'frontier-1', 'outcome': 'SUCCEEDED', 'code': ''},
                {'t_mono': 500, 'type': 'mapping', 'state': 'RUNNING'}]
        self.assertEqual(self.verdict(gate, [], 510)[1], 'EXPLORING')

    def test_missing_run(self):
        code, _ = quiet(ex.main, ['--v6', str(tmp())])
        self.assertEqual(code, 2)


class Evidence(unittest.TestCase):
    def build(self):
        d = tmp()
        c = d / 'central'
        (c / 'checkpoints/s/ckpt_000001').mkdir(parents=True)
        (c / 'checkpoints/s/ckpt_000001/map.pgm').write_bytes(b'x')
        (c / 'preserve/UNVERIFIED_EMERGENCY_1').mkdir(parents=True)
        (c / 'preserve/UNVERIFIED_EMERGENCY_1/EMERGENCY.json').write_text('{}')
        (c / 'secrets').mkdir()
        (c / 'secrets/plain.txt').write_text('SECRET-A')
        (c / 'ipc').mkdir()
        (c / 'ipc/x').write_text('SECRET-B')
        for name in ('robot.token', 'net.hmac', 'id.pem', 'auth.json', 'my_secret.txt', 'k.key', '.env'):
            (c / name).write_text('SECRET-C')
        (c / 'central_real_log.txt').write_text('2026-11-30T18:09:01+09:00 start central_graph pid=1\n')
        outside = d / 'outside.txt'
        outside.write_text('SECRET-D')
        (c / 'link').symlink_to(outside)
        return d, c

    def test_secrets_excluded_sources_untouched(self):
        d, c = self.build()
        before = sorted((str(p), p.lstat().st_size) for p in c.rglob('*'))
        out = d / 'evidence'
        os.environ['EVIDENCE_ALLOW_TMP'] = '1'
        code, text = quiet(ev.main, ['--out', str(out), '--central', str(c)])
        self.assertEqual(code, 0, text)
        self.assertIn('EVIDENCE_OK', text)
        for p in out.rglob('*'):
            if p.is_file() and p.name != 'manifest.json':
                self.assertNotIn(b'SECRET-', p.read_bytes(), p)
        classes = {m['map_class'] for m in json.loads((out / 'manifest.json').read_text())['maps']}
        self.assertEqual(classes, {'CHECKPOINT', 'UNVERIFIED_EMERGENCY'})
        for line in (out / 'SHA256SUMS').read_text().splitlines():
            digest, rel = line.split('  ', 1)
            self.assertEqual(ev.sha256(out / rel), digest)
        self.assertEqual(before, sorted((str(p), p.lstat().st_size) for p in c.rglob('*')))

    def test_only_overlapping_runs(self):
        d, c = self.build()
        start = ev.start_time(c)
        for p in c.rglob('*'):
            if p.is_file() and not p.is_symlink():
                os.utime(p, (start + 300, start + 300))
        for name, t in (('before', start - 3600), ('during', start + 100), ('after', start + 3600)):
            run = d / 'v6/candidate/central/runs' / name
            run.mkdir(parents=True)
            (run / 'gate_log.jsonl').write_text('{}\n')
            os.utime(run / 'gate_log.jsonl', (t, t))
        self.assertEqual([p.name for p in ev.runs_for(d / 'v6/candidate/central/runs', [c])], ['during'])

    def test_refusals(self):
        d, c = self.build()
        os.environ['EVIDENCE_ALLOW_TMP'] = '1'
        (d / 'exists').mkdir()
        for argv in (['--out', str(d / 'exists'), '--central', str(c)], ['--out', str(c / 'in'), '--central', str(c)],
                     ['--out', str(d / 'n')], ['--out', str(d / 'n2'), '--central', str(d / 'absent')]):
            self.assertEqual(quiet(ev.main, argv)[0], 2, argv)
        self.assertFalse((c / 'in').exists())

    def test_tmp_refused_without_override(self):
        d, c = self.build()
        os.environ.pop('EVIDENCE_ALLOW_TMP', None)
        if not str(d).startswith('/tmp/'):
            self.skipTest('TMPDIR이 /tmp 밖이다')
        self.assertEqual(quiet(ev.main, ['--out', str(d / 'e'), '--central', str(c)])[0], 2)


QUIET_JSON = json.dumps({'quiet': True, 'report_fresh': True, 'robot': {}}) + '\nCLI_RESULT status OK 0\n'
LOUD_JSON = json.dumps({'quiet': False, 'report_fresh': True, 'robot': {}}) + '\nCLI_RESULT status OK 0\n'


class Sequence(unittest.TestCase):
    def make(self, stage, answers=None, status=QUIET_JSON, results=None, extra=()):
        d = tmp()
        a = seq.parse(['--stage', stage, '--v6', str(d / 'v6'), '--central', str(d / 'central'), '--token-file', str(d / 'tok'),
                       '--log', str(d / 'log.txt'), *extra])
        calls = []
        defaults = {'save': (0, 'SAVE_OK dir=x\n'), 'classify': (0, 'MAP_CLASS TF_VERIFIED_RESTORE_CANDIDATE reason=OK\n'),
                    'restore': (0, 'RESTORE_PASS x\n'), 'emergency': (0, 'EMERGENCY_SAVED dir=x\n'), 'status': (0, status),
                    'halt': (0, 'CLI_RESULT halt OK 0\n'), 'snapshot': (0, 'SNAPSHOT_OK file=x\n'),
                    'continuity': (0, 'MAP_CONTINUITY SAME {}\n')}
        defaults.update(results or {})

        def run(argv, timeout):
            key = next((k for k in defaults if k in argv), None)
            calls.append(key or Path(argv[1]).name)
            return defaults.get(key, (0, 'EXPLORE_STATUS EXPLORING\n'))
        queue = list(answers) if answers is not None else None

        def ask(prompt):
            if queue is None:
                return 'y' if '[y/abort]' in prompt else 'done'
            if not queue:
                raise EOFError
            return queue.pop(0)
        code, text = quiet(seq.Sequence(a, ask=ask, run=run).execute)
        return code, text, calls

    def test_mapping_normal(self):
        code, text, calls = self.make('mapping')
        self.assertEqual(code, 0, text)
        self.assertIn('save', calls)
        self.assertNotIn('halt', calls)

    def test_never_runs_motion_commands(self):
        for stage, extra in (('mapping', ()), ('restore', ('--save', 's', '--new-central', 'n')), ('latch', ()), ('recover', ()), ('finish', ())):
            _, _, calls = self.make(stage, extra=extra)
            self.assertFalse(set(calls) & {'session', 'arm', 'start', 'resume', 'goal', 'lease'}, (stage, calls))

    def test_abort_and_eof_send_only_halt(self):
        for answers in (['abort'], []):
            code, _, calls = self.make('mapping', answers=answers)
            self.assertEqual((code, calls), (3, ['halt']))

    def test_unexpected_input_stops(self):
        code, _, calls = self.make('mapping', answers=['yes'])
        self.assertEqual((code, calls), (1, []))

    def test_failed_save_stops(self):
        code, _, _ = self.make('mapping', results={'save': (1, 'SAVE_FAIL NO_TF\n')})
        self.assertEqual(code, 1)

    def test_restore_requires_quiet_and_candidate(self):
        extra = ('--save', 's', '--new-central', 'n')
        code, text, calls = self.make('restore', status=LOUD_JSON, extra=extra)
        self.assertEqual(code, 1, text)
        self.assertNotIn('restore', calls)
        code, _, calls = self.make('restore', results={'status': (4, 'CLI_RESULT status UNCONFIRMED 4\n')}, extra=extra)
        self.assertEqual((code, 'restore' in calls), (1, False))
        code, _, calls = self.make('restore', results={'classify': (1, 'MAP_CLASS UNVERIFIED_EMERGENCY\n')}, extra=extra)
        self.assertEqual((code, calls), (1, ['classify']))
        code, _, calls = self.make('restore', results={'restore': (1, 'RESTORE_FAIL x\n')}, extra=extra)
        self.assertEqual(code, 1)
        self.assertNotIn('save', calls)

    def test_latch_halts_then_preserves(self):
        code, text, calls = self.make('latch', results={'halt': (4, 'CLI_RESULT halt UNCONFIRMED 4\n')})
        self.assertEqual(code, 0, text)
        self.assertEqual(calls[:2], ['halt', 'emergency'])
        self.assertIn('halt가 확인되지 않았다', text)

    def test_recover_order_and_continuity_gate(self):
        code, text, calls = self.make('recover')
        self.assertEqual(code, 0, text)
        self.assertEqual(calls, ['halt', 'emergency', 'snapshot', 'snapshot', 'continuity'])
        for bad in ('CHANGED', 'UNKNOWN'):
            code, _, _ = self.make('recover', results={'continuity': (1, 'MAP_CONTINUITY %s {}\n' % bad)})
            self.assertEqual(code, 1)

    def test_existing_log_refused(self):
        d = tmp()
        (d / 'log').write_text('keep')
        code, _ = quiet(seq.main, ['--stage', 'finish', '--v6', 'v', '--central', 'c', '--token-file', 't', '--log', str(d / 'log')])
        self.assertEqual((code, (d / 'log').read_text()), (2, 'keep'))


if __name__ == '__main__':
    unittest.main()
