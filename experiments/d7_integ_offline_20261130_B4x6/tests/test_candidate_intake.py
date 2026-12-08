"""[2026-11-30 Claude-03] 접수 검사기 시험. 작은 가짜 기준선에서 모든 거부 조건을 보고, 마지막에 실제 V3e(읽기만)로 확인한다."""
import contextlib, difflib, hashlib, io, json, os, sys, tempfile, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'tools'))
import candidate_intake as ci
V3E = ROOT.parent / 'd5_integ_v3e_20261130_S7c5'
WEB = 'candidate/fleet_control/server/fleet_server/x.py'; GATE = 'candidate/gate/g.py'; CK = 'candidate/central/map_checkpoint_core.py'
HB = "def f(e, binder):\n    %s\n    return {%s\n            'x': 1}\n" % ci.HEARTBEAT_LINES
h = lambda b: hashlib.sha256(b if isinstance(b, bytes) else b.encode()).hexdigest()


def udiff(path, old, new, created=False):
    return ''.join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), '/dev/null' if created else 'a/' + path, 'b/' + path))


class Intake(unittest.TestCase):
    def setUp(self):
        self.t = tempfile.TemporaryDirectory(); self.b = Path(self.t.name, 'base'); self.s = Path(self.t.name, 'sub'); self.s.mkdir()
        self.src = {WEB: 'a = 1\nb = 2\nc = 3\n', GATE: 'g = 1\n', CK: 'k = 1\n', ci.ADAPTER: HB, ci.AGENT + 'motion_watchdog.py': 'w = 1\n'}
        for p, t in self.src.items():
            (self.b / p).parent.mkdir(parents=True, exist_ok=True); (self.b / p).write_text(t)
        (self.b / 'baseline').mkdir()
        (self.b / 'baseline/candidate.sha256').write_text(''.join('%s  %s\n' % (h(t), p) for p, t in self.src.items()))

    def tearDown(self): self.t.cleanup()

    def make(self, changes, owner='Claude-04', patch=None, **over):
        text = patch if patch is not None else ''.join(udiff(p, self.src.get(p, ''), n, p not in self.src) for p, n in changes.items())
        (self.s / 'c.patch').write_text(text); (self.s / 't.log').write_text('Ran 3 tests\nOK\n')
        d = {'schema': ci.SCHEMA, 'owner': owner, 'base_manifest_sha256': ci.sha(self.b / 'baseline/candidate.sha256'), 'patch': 'c.patch', 'patch_sha256': h(text),
             'files': {p: {'base': h(self.src[p]) if p in self.src else None, 'new': h(n)} for p, n in changes.items()},
             'tests': [{'name': 'u', 'level': 'unit', 'status': 'PASS', 'log': 't.log', 'log_sha256': ci.sha(self.s / 't.log')}], 'unverified': ['runtime'], 'blocking': []}
        d.update(over); (self.s / 'submission.json').write_text(json.dumps(d)); return d

    def run_(self):
        before = {p: h((self.b / p).read_bytes()) for p in self.src}
        o = io.StringIO()
        with contextlib.redirect_stdout(o): rc = ci.main(['--base', str(self.b), '--submission', str(self.s)])
        self.assertEqual(before, {p: h((self.b / p).read_bytes()) for p in self.src})      # 기준선은 어떤 경우에도 그대로
        r = json.loads(o.getvalue()); self.assertEqual(rc, ci.CODES[r['verdict']]); return r

    def rejected(self, code):
        r = self.run_(); self.assertEqual(r['verdict'], 'REJECTED', r); self.assertIn(code, r['reason'])

    def held(self, code):
        r = self.run_(); self.assertEqual(r['verdict'], 'HOLD', r); self.assertTrue(any(code in x for x in r['hold']), r)

    def test_ready_is_not_a_pass(self):
        self.make({WEB: 'a = 1\nb = 5\nc = 3\n', 'candidate/fleet_control/server/new.py': 'n = 1\n'})
        r = self.run_(); self.assertEqual(r['verdict'], 'READY_FOR_REVIEW', r); self.assertIn('not a test pass', r['meaning']); self.assertEqual(r['unverified'], ['runtime'])
        self.assertNotIn('PASS', ci.CODES); self.assertNotIn('APPROVED', ci.CODES)

    def test_changed_or_extra_base_refused(self):
        self.make({WEB: 'a = 9\n'}); p = self.b / 'candidate/extra.py'; p.write_text('x'); self.rejected('BASE_EXTRA_FILE')
        self.src['candidate/extra.py'] = 'x'
        (self.b / GATE).write_text('changed\n'); self.rejected('BASE_CHANGED')

    def test_listed_file_outside_candidate_is_checked_but_not_patchable(self):   # u1에서 발견: V3e 목록에는 clock_ingest 등이 있다
        self.src['clock_ingest/n.cpp'] = 'c\n'; (self.b / 'clock_ingest').mkdir(); (self.b / 'clock_ingest/n.cpp').write_text('c\n')
        (self.b / 'baseline/candidate.sha256').write_text(''.join('%s  %s\n' % (h(t), p) for p, t in self.src.items()))
        self.make({WEB: 'a = 9\nb = 2\nc = 3\n'}); self.assertEqual(self.run_()['verdict'], 'READY_FOR_REVIEW')
        self.make({'clock_ingest/n.cpp': 'd\n'}); self.rejected('UNSAFE_PATH')
        (self.b / 'clock_ingest/n.cpp').write_text('x\n'); self.make({WEB: 'a = 9\nb = 2\nc = 3\n'}); self.rejected('BASE_CHANGED')

    def test_wrong_base_patch_hash_schema(self):
        self.make({WEB: 'a = 9\n'}, base_manifest_sha256='0' * 64); self.rejected('WRONG_BASE')
        self.make({WEB: 'a = 9\n'}, patch_sha256='0' * 64); self.rejected('PATCH_HASH')
        self.make({WEB: 'a = 9\n'}, schema='x'); self.rejected('SCHEMA_OR_OWNER')
        self.make({WEB: 'a = 9\n'}, owner='Codex'); self.rejected('SCHEMA_OR_OWNER')
        for bad in (None, 'x', [''], [1]): self.make({WEB: 'a = 9\n'}, blocking=bad); self.rejected('FIELD blocking')
        (self.s / 'submission.json').write_text('[]'); self.rejected('SCHEMA'); (self.s / 'submission.json').write_text('{'); self.rejected('INTERNAL')

    def test_hidden_extra_file_in_patch(self):
        n = 'a = 9\nb = 2\nc = 3\n'
        self.make({WEB: n}, patch=udiff(WEB, self.src[WEB], n) + udiff(GATE, 'g = 1\n', 'g = 2\n')); self.rejected('DECLARED_FILES_DIFFER')

    def test_wrong_result_or_base_hash(self):
        n = 'a = 9\nb = 2\nc = 3\n'
        d = self.make({WEB: n}); d['files'][WEB]['new'] = '1' * 64; self.make({WEB: n}, files=d['files']); self.rejected('RESULT_DIFFERS')
        d['files'][WEB] = {'base': '1' * 64, 'new': h(n)}; self.make({WEB: n}, files=d['files']); self.rejected('FILE_BASE')

    def test_patch_from_other_version_refused(self):               # 다른 판에서 만든 패치: 문맥 불일치, 위치 어긋남
        old = 'a = 1\nb = 0\nc = 3\n'; new = 'a = 9\nb = 0\nc = 3\n'
        self.make({WEB: 'a = 9\nb = 2\nc = 3\n'}, patch=udiff(WEB, old, new)); self.rejected('PATCH_DOES_NOT_APPLY')
        long = ''.join('l%d\n' % i for i in range(30)); self.src[WEB] = long; (self.b / WEB).write_text(long)
        (self.b / 'baseline/candidate.sha256').write_text(''.join('%s  %s\n' % (h(t), p) for p, t in self.src.items()))
        shifted = 'x\nx\n' + long
        self.make({WEB: long.replace('l15\n', 'L\n')}, patch=udiff(WEB, shifted, shifted.replace('l15\n', 'L\n'))); self.rejected('PATCH_OFFSET')

    def test_unsafe_paths_and_links(self):
        for bad in ('candidate/../evil.py', '/etc/x', 'baseline/candidate.sha256', 'candidate/a b.py', 'candidate//x.py'):
            self.make({WEB: 'a = 9\n'}, patch='--- /dev/null\n+++ b/%s\n@@ -0,0 +1 @@\n+x\n' % bad); self.rejected('UNSAFE_PATH')
        self.make({WEB: 'a = 9\n'}, patch='../base/x'); self.rejected('PATCH')
        d = self.make({WEB: 'a = 9\nb = 2\nc = 3\n'}); out = Path(self.t.name, 'out.log'); out.write_text('OK'); (self.s / 'l.log').symlink_to(out)
        d['tests'][0].update(log='l.log', log_sha256=ci.sha(out)); self.make({WEB: 'a = 9\nb = 2\nc = 3\n'}, tests=d['tests']); self.rejected('SYMLINK')

    def test_unsupported_or_malformed_patches(self):
        n = 'a = 9\nb = 2\nc = 3\n'; ok = udiff(WEB, self.src[WEB], n)
        for pre in ('rename from a\n', 'deleted file mode 100644\n', 'old mode 100644\n', 'GIT binary patch\n', 'new file mode 100755\n', 'new file mode 120000\n'):
            self.make({WEB: n}, patch=pre + ok); self.rejected('PATCH_UNSUPPORTED')
        self.make({WEB: n}, patch='--- a/%s\n+++ /dev/null\n@@ -1 +0,0 @@\n-a\n' % WEB); self.rejected('PATCH_HEADER')
        self.make({WEB: n}, patch='--- a/%s\n+++ b/%s\n@@ -1 +1 @@\n-a\n+b\n' % (GATE, WEB)); self.rejected('PATCH_HEADER')
        self.make({WEB: n}, patch=ok + '@@ -9 +9 @@\n-x\n'); self.rejected('PATCH_MALFORMED')
        self.make({WEB: n}, patch=''); self.rejected('PATCH_EMPTY'); self.make({WEB: n}, patch=ok + ok); self.rejected('PATCH_EMPTY_OR_DUPLICATE')

    def test_dashes_inside_hunk_are_not_headers(self):
        self.src[WEB] = '-- old\nb = 2\n'; (self.b / WEB).write_text(self.src[WEB])
        (self.b / 'baseline/candidate.sha256').write_text(''.join('%s  %s\n' % (h(t), p) for p, t in self.src.items()))
        self.make({WEB: '++ new\nb = 2\n'}); self.assertEqual(self.run_()['verdict'], 'READY_FOR_REVIEW')

    def test_boundaries(self):
        for owner, path, code in (('Claude-04', GATE, 'SHARED'), ('Claude-04', CK, 'OUTSIDE'), ('Claude-05', WEB, 'OUTSIDE'), ('Claude-06', WEB, 'DDS_CHANGE'),
                                  ('Claude-06', GATE, 'SHARED'), ('Claude-04', ci.AGENT + 'motion_watchdog.py', 'JOINT_OR_WATCHDOG')):
            self.make({path: self.src[path] + 'z = 1\n'}, owner=owner); self.held(code)
        self.make({ci.ADAPTER: HB + 'z = 1\n'}); self.held('ADAPTER_SHUTDOWN')
        self.make({CK: 'k = 2\n'}, owner='Claude-05'); self.assertEqual(self.run_()['verdict'], 'READY_FOR_REVIEW')

    def test_heartbeat_check_is_preserved(self):                   # V9t4 판으로 되돌리거나 주석으로 막으면 통합본을 만든 담당이어도 HOLD
        weak = HB.replace('type(hb_age) in (int, float) and 0 <= hb_age < 0.5', "(binder.get('edge_heartbeat_age_s') or 9) < 0.5")
        self.make({ci.ADAPTER: weak}, owner='Claude-03'); self.held('PRESERVED_HEARTBEAT')
        self.make({ci.ADAPTER: HB.replace('0 <= hb_age', 'hb_age')}, owner='Claude-03'); self.held('PRESERVED_HEARTBEAT')
        self.make({ci.ADAPTER: HB + 'z = 1\n'}, owner='Claude-03'); self.assertEqual(self.run_()['verdict'], 'READY_FOR_REVIEW')

    def test_tests_and_blocking_items(self):
        n = {WEB: 'a = 9\nb = 2\nc = 3\n'}; self.make(n, blocking=['D1 not reproduced']); self.held('BLOCKING D1')
        d = self.make(n); T = d['tests'][0]
        for st in ('FAIL', 'SKIP', 'NOT_RUN'): self.make(n, tests=[T, dict(T, name='x', status=st)]); self.held('TEST_' + st)
        self.make(n, tests=[T, {'name': 'x', 'level': 'gazebo', 'status': 'NOT_RUN'}]); self.held('TEST_NOT_RUN')
        self.make(n, tests=[dict(T, level='static')]); self.held('NO_EXECUTED_TEST_PASS')
        for bad in (dict(T, log_sha256='0' * 64), {k: v for k, v in T.items() if k != 'log'}, dict(T, status='OK'), dict(T, level='robot'), 'x'):
            self.make(n, tests=[bad]); self.assertEqual(self.run_()['verdict'], 'REJECTED', bad)
        self.make(n, tests=[]); self.rejected('TESTS_MISSING')
        (self.s / 'e.log').write_text(''); self.make(n, tests=[dict(T, log='e.log', log_sha256=ci.sha(self.s / 'e.log'))]); self.rejected('TEST_LOG')

    def test_no_change_and_output_not_overwritten(self):
        self.make({WEB: self.src[WEB]}, patch='--- a/%s\n+++ b/%s\n@@ -1 +1 @@\n-a = 1\n+a = 1\n' % (WEB, WEB)); self.rejected('NO_CHANGE')
        out = Path(self.t.name, 'o.json'); out.write_text('keep')
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(FileExistsError):
            ci.main(['--base', str(self.b), '--submission', str(self.s), '--out', str(out)])
        self.assertEqual(out.read_text(), 'keep')

    def test_real_v3e_and_v9t4_downgrade(self):                    # 실제 동결본(읽기만): V9t4 판으로 되돌리는 패치를 잡아내는가
        want, base_id = ci.load_base(V3E); self.assertGreater(len(want), 500)
        old = (V3E / ci.ADAPTER).read_text(); new = (ROOT.parent / 'd5_web_v3_20261129_V9t4' / ci.ADAPTER).read_text(); self.assertNotEqual(old, new)
        self.src = {ci.ADAPTER: old}; self.make({ci.ADAPTER: new}, owner='Claude-03', base_manifest_sha256=base_id)
        r = ci.check(V3E, self.s); self.assertEqual(r['verdict'], 'HOLD'); self.assertIn('PRESERVED_HEARTBEAT_CHECK_CHANGED', r['hold'])
        self.assertEqual(ci.sha(V3E / ci.ADAPTER), want[ci.ADAPTER])


if __name__ == '__main__':
    unittest.main(verbosity=1)
