"""[2026-11-30 Claude-03] 체크포인트 내보내기 ↔ V3e의 실제 MapRegistry 결합 시험(오프라인, ROS·HTTP 없음).
입력: Claude-05 격리 시험의 체크포인트(읽기 전용, 실제 slam_toolbox 출력 + 합성 센서 — 실차 지도가 아니다). 변조 시험은 임시 사본에만 한다."""
import contextlib, glob, hashlib, io, json, os, shutil, sys, tempfile, types, unittest
from pathlib import Path
from unittest import mock
HERE = Path(__file__).resolve().parents[1]; EXP = HERE.parent
CAND = Path(os.environ.get('D7_CANDIDATE', EXP / 'd5_integ_v3e_20261130_S7c5/candidate'))
sys.path[:0] = [str(HERE / 'central'), str(CAND / 'central'), str(CAND / 'fleet_control/server')]
import checkpoint_export as ce
import map_checkpoint_core as core
from fleet_server import map_registry as mr

SAMPLES = {}
for p in sorted(glob.glob(str(EXP / 'd6_map_ckpt_20261129_P2c7/runs_ros/*/ckpt/*/ckpt_[0-9]*/manifest.json'))):
    with contextlib.suppress(core.CheckpointError):
        SAMPLES.setdefault(core.CheckpointStore.verify(Path(p).parent)['consistency']['level'], Path(p).parent)


class Export(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.t = Path(self.tmp.name)
        self.reg = mr.MapRegistry(str(self.t / 'r.sqlite'), str(self.t / 'store'))
        self.reg.create_facility('fac', 'F', actor='t'); self.reg.create_building('bld', 'fac', 'B', actor='t'); self.reg.create_floor('fl-1', 'bld', 'L1', actor='t')
        self.admin = types.SimpleNamespace(name='adm', role='admin', can_read=lambda: True, can_control=lambda: True)

    def tearDown(self):
        self.reg.close(); self.tmp.cleanup()

    def post(self, body, key='k1'):
        return self.reg.dispatch_write('POST', '/api/v1/map-registry/maps', self.admin, body=json.dumps(body).encode(), headers={'Idempotency-Key': key})

    def copy(self, level='CONSISTENT'):
        d = self.t / 'ckpt_000001'; shutil.copytree(SAMPLES[level], d); return d

    def code(self, *a, **k):
        with self.assertRaises(ce.ExportError) as c: ce.build_request(core, *a, **k)
        return c.exception.code

    def test_all_levels_have_real_samples(self):
        self.assertEqual(set(SAMPLES), set(ce.LEVELS))                        # 표본이 없어 시험이 비는 것을 통과로 세지 않는다

    def test_registers_through_real_registry_as_unverified(self):
        for i, level in enumerate(ce.LEVELS):
            src = SAMPLES[level]; before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in src.iterdir() if p.is_file()}
            body = ce.build_request(core, src, 'fl-1', 'ckpt-%d' % i, accept_level=None if level == 'CONSISTENT' else level)
            st, res, _ = self.post(body, 'k%d' % i)
            self.assertEqual(st, 201, res)
            mv = res['map_version']; self.assertEqual(mv['verification_status'], 'UNVERIFIED')
            self.assertTrue(self.reg.verify_bundle_integrity(mv['map_version_id'])['ok'])
            row = self.reg.one('SELECT storage_key FROM map_versions WHERE map_version_id=?', (mv['map_version_id'],))
            stored = [hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(self.reg.bundles_dir, row['storage_key']).rglob('*') if p.is_file()]
            man = json.loads((src / 'manifest.json').read_text())
            for k in core.FILES: self.assertIn(man['files'][k]['sha256'], stored, k)   # 저장소에 4개 파일이 바이트 그대로 있다
            self.assertIn('consistency=' + level, json.dumps(self.reg.get_map_version(mv['map_version_id']), default=str))
            self.assertEqual(before, {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in src.iterdir() if p.is_file()})

    def test_replay_does_not_duplicate(self):
        body = ce.build_request(core, SAMPLES['CONSISTENT'], 'fl-1', 'x')
        self.assertEqual(self.post(body)[0], 201); self.assertIn(self.post(body)[0], (200, 201)); self.assertIn(self.post(body, 'k2')[0], (200, 201))
        self.assertEqual(self.reg.one('SELECT COUNT(*) AS n FROM map_versions')['n'], 1)

    def test_inconsistent_needs_exact_level(self):
        self.assertEqual(self.code(SAMPLES['TIME_SKEWED'], 'fl-1', 'x'), 'LEVEL_NOT_ACCEPTED')
        self.assertEqual(self.code(SAMPLES['TIME_SKEWED'], 'fl-1', 'x', accept_level='UNKNOWN_MOTION'), 'LEVEL_NOT_ACCEPTED')

    def test_each_tampered_or_missing_file_refused(self):
        for i, name in enumerate(list(core.FILES.values()) + ['manifest.json']):
            for mode in ('flip', 'gone'):
                d = self.t / ('c%d%s' % (i, mode)) / 'ckpt_000001'; shutil.copytree(SAMPLES['CONSISTENT'], d); p = d / name
                if mode == 'gone': p.rename(d / 'moved.bin')
                else:
                    b = bytearray(p.read_bytes()); b[len(b) // 2] ^= 0xFF; p.write_bytes(bytes(b))
                self.assertEqual(self.code(d, 'fl-1', 'x'), 'CHECKPOINT_INVALID', (name, mode))

    def test_staging_symlink_and_unknown_level_refused(self):
        d = self.copy(); s = self.t / 'ckpt_000002.staging'; shutil.copytree(d, s)
        self.assertEqual(self.code(s, 'fl-1', 'x'), 'CHECKPOINT_INVALID')
        real = self.t / 'outside.pgm'; (d / 'map.pgm').rename(real); (d / 'map.pgm').symlink_to(real)
        self.assertEqual(self.code(d, 'fl-1', 'x'), 'SYMLINK_REFUSED')
        e = self.t / 'e' / 'ckpt_000001'; shutil.copytree(SAMPLES['CONSISTENT'], e); m = json.loads((e / 'manifest.json').read_text())
        m['consistency']['level'] = 'GOOD'; (e / 'manifest.json').write_text(json.dumps(m))
        self.assertEqual(self.code(e, 'fl-1', 'x'), 'LEVEL_UNKNOWN')

    def test_change_between_verify_and_read_refused(self):
        real = core.CheckpointStore.verify
        for i, name in enumerate(('graph.data', 'manifest.json')):
            d = self.t / ('r%d' % i) / 'ckpt_000001'; shutil.copytree(SAMPLES['CONSISTENT'], d)
            def racing(path, d=d, name=name):
                m = real(path)
                if name == 'manifest.json':
                    x = json.loads((d / name).read_text()); x['trigger'] = 'CHANGED'; (d / name).write_text(json.dumps(x))
                else: (d / name).write_bytes((d / name).read_bytes() + b'x')
                return m
            with mock.patch.object(core.CheckpointStore, 'verify', staticmethod(racing)):
                self.assertEqual(self.code(d, 'fl-1', 'x'), 'CHANGED_AFTER_VERIFY', name)

    def test_size_limit_matches_server_and_is_enforced(self):
        self.assertEqual(ce.MAX_BODY, mr.MAX_HTTP_WRITE_BODY_BYTES)
        with mock.patch.object(ce, 'MAX_BODY', 1000):
            self.assertEqual(self.code(SAMPLES['CONSISTENT'], 'fl-1', 'x'), 'REQUEST_TOO_LARGE')

    def test_corrupted_upload_refused_by_registry(self):
        body = ce.build_request(core, SAMPLES['CONSISTENT'], 'fl-1', 'x'); body['expected_checksums']['pgm_sha256'] = '0' * 64
        self.assertGreaterEqual(self.post(body)[0], 400)
        self.assertEqual(self.reg.one('SELECT COUNT(*) AS n FROM map_versions')['n'], 0)

    def test_cli_output_mode_and_no_overwrite(self):
        out = self.t / 'req.json'; a = ['--central', str(CAND / 'central'), '--checkpoint', str(SAMPLES['CONSISTENT']), '--floor-id', 'fl-1', '--label', 'x', '--out', str(out)]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(ce.main(a), 0); self.assertEqual(out.stat().st_mode & 0o777, 0o600); h = out.read_bytes()
            self.assertEqual(ce.main(a), 3)
        self.assertEqual(out.read_bytes(), h)


if __name__ == '__main__':
    unittest.main(verbosity=1)
