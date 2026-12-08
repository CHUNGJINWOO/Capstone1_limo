"""복구 묶음(map_bundle) 오프라인 시험: 만들기·검증·서버 이름 변환·되돌리기·거부 코드, V3e의 실제 MapRegistry로 로컬 등록(임시 DB).

HTTP·인증·웹·ROS 런타임은 시험하지 않는다. 실행: python3 -s -B test_map_bundle.py (ROS source 뒤 — fixture import 때문)
"""
import json
import shutil
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_restore_core as rt                                        # noqa: E402  (확정 저장본 fixture)

fx, core, restore = rt.fx, rt.core, rt.restore
import map_bundle as mb                                               # noqa: E402

CAND = fx.CAND


def tree(root: Path):
    return {str(p.relative_to(root)): core.sha256_file(p) for p in sorted(root.rglob('*')) if p.is_file()}


class _Bundle(rt._Restore):
    def exported(self):
        d = self.make()
        out = fx.tmpdir('bundle_') / 'b1'
        index = mb.export_bundle(self.root, d, out, fx.write_json)
        return d, out, index


class ExportTest(_Bundle):
    def test_layout_and_bytes(self):
        d, out, index = self.exported()
        session = d.parent.name
        self.assertEqual(sorted(tree(out)), sorted(['BUNDLE.json'] + mb._layout(session, d.name)))
        for rel, digest in tree(out).items():
            if rel != 'BUNDLE.json':
                self.assertEqual(digest, core.sha256_file(self.root / rel), rel)
        self.assertEqual(index['schema'], mb.BUNDLE_SCHEMA)
        v = mb.verify_bundle(out)
        self.assertEqual((v['ok'], v['problems']), (True, []))
        self.assertTrue(restore.static_verify(out, out / session / d.name).graph_load_permitted)

    def test_source_untouched_and_unanchored_refused(self):
        d, out, _ = self.exported()
        before = self.tree_state()
        mb.verify_bundle(out)
        self.assertEqual(self.tree_state(), before)
        (d.parent / 'anchors' / (d.name + '.json')).rename(d.parent / 'anchors' / 'moved')
        with self.assertRaises(mb.BundleError) as c:
            mb.export_bundle(self.root, d, fx.tmpdir('bundle_') / 'b2', fx.write_json)
        self.assertEqual(c.exception.code, 'BUNDLE_SOURCE_NOT_VERIFIED')

    def test_output_rules(self):
        d, out, _ = self.exported()
        for target, code in ((out, 'OUTPUT_EXISTS'), (self.root / 'inside', 'OUTPUT_OVERLAPS_SOURCE')):
            with self.assertRaises(mb.BundleError) as c:
                mb.export_bundle(self.root, d, target, fx.write_json)
            self.assertEqual(c.exception.code, code)

    def test_interrupted_export_not_a_bundle(self):
        d = self.make()
        out = fx.tmpdir('bundle_') / 'b3'

        def failing(path, value):
            raise OSError(28, 'No space left on device')
        with self.assertRaises(OSError):
            mb.export_bundle(self.root, d, out, failing)
        self.assertFalse(out.exists())
        staging = out.with_name('b3.staging')
        self.assertTrue(staging.is_dir())                                # 남겨 둔다
        self.assertEqual(mb.verify_bundle(staging)['problems'], ['TRANSFER_INTERRUPTED'])


class VerifyTest(_Bundle):
    def damaged(self, action):
        _, out, index = self.exported()
        action(out, index)
        v = mb.verify_bundle(out)
        self.assertFalse(v['ok'])
        return v['problems']

    def test_codes(self):
        ckpt = lambda out, i: out / i['session'] / i['checkpoint']
        self.assertEqual(self.damaged(lambda o, i: (o / 'BUNDLE.json').rename(o / 'x')), ['TRANSFER_INTERRUPTED'])
        p = self.damaged(lambda o, i: rt.flip_byte(ckpt(o, i) / 'graph.data'))
        self.assertTrue(any(x.startswith('TRANSFER_HASH_MISMATCH') for x in p) and 'STATIC:data=HASH_MISMATCH' in p, p)
        p = self.damaged(lambda o, i: (o / i['session'] / 'anchors' / (i['checkpoint'] + '.json')).rename(o / 'a.moved'))
        self.assertTrue(any(x.startswith('BUNDLE_INCOMPLETE') for x in p) and 'STATIC:anchor=ANCHOR_MISSING' in p, p)
        p = self.damaged(lambda o, i: (o / 'extra.bin').write_bytes(b'1'))
        self.assertEqual(p, ['BUNDLE_EXTRA_FILE:extra.bin'])
        p = self.damaged(lambda o, i: (o / 'link').symlink_to(o / 'BUNDLE.json'))
        self.assertTrue(any(x.startswith('SYMLINK') for x in p), p)
        self.assertEqual(self.damaged(lambda o, i: (o / 'BUNDLE.json').write_text('{')), ['BUNDLE_INDEX_INVALID'])

    def test_forged_index_cannot_replace_anchor(self):
        """BUNDLE.json 해시를 새로 계산해도 manifest를 바꾸면 앵커에서 거부된다(색인은 앵커가 아니다)."""
        def forge(o, i):
            m = o / i['session'] / i['checkpoint'] / 'manifest.json'
            data = json.loads(m.read_text())
            data['trigger'] = 'FORGED'
            m.write_text(json.dumps(data))
            idx = json.loads((o / 'BUNDLE.json').read_text())
            for e in idx['files']:
                if e['path'].endswith('manifest.json'):
                    e.update(size=m.stat().st_size, sha256=core.sha256_file(m))
            (o / 'BUNDLE.json').write_text(json.dumps(idx))
        self.assertIn('STATIC:anchor=ANCHOR_MISMATCH', self.damaged(forge))


class RegistryRoundTripTest(_Bundle):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(CAND / 'fleet_control/server'))
        from fleet_server import map_registry
        cls.mr = map_registry

    def test_limits_match_server(self):
        self.assertEqual(mb.HTTP_BODY_LIMIT, self.mr.MAX_HTTP_WRITE_BODY_BYTES)
        self.assertEqual(mb.POSEGRAPH_LIMIT, self.mr.MAX_POSEGRAPH_BYTES)

    def test_register_locally_then_rebuild(self):
        """V3e의 실제 MapRegistry에 임시 DB로 등록 → 서버가 저장한 파일 + 원본 manifest·anchor로 묶음을 되돌리면 검증 통과."""
        d, out, _ = self.exported()
        req = mb.registry_request(out)
        work = fx.tmpdir('registry_')
        registry = self.mr.MapRegistry(str(work / 'fleet.db'), str(work / 'bundles'))
        kwargs = dict(req['register_map_bundle_from_dir'])
        registry.create_facility('fac', 'F', actor='t')
        registry.create_building('bld', 'fac', 'B', actor='t')
        registry.create_floor('fl-1', 'bld', 'L1', actor='t')
        self.assertEqual(kwargs['label'], 'ckpt_%s_%s' % (d.parent.name[:8], d.name[-6:]))
        result = registry.register_map_bundle_from_dir(floor_id='fl-1', actor='test', actor_role='admin', **kwargs)
        row = result['map_version']
        mvid = row['map_version_id']
        self.assertEqual((result['created'], row['verification_status']), (True, 'UNVERIFIED'))
        self.assertTrue(registry.verify_bundle_integrity(mvid)['ok'])
        files = fx.tmpdir('served_')
        for name in mb.REGISTRY_NAMES:
            (files / name).write_bytes(registry.read_bundle_file(mvid, name))
        manifest_bytes = Path(req['keep_with_registration'][0]).read_bytes()
        anchor_bytes = Path(req['keep_with_registration'][1]).read_bytes()
        back = fx.tmpdir('back_') / 'b'
        mb.from_registry(files, manifest_bytes, anchor_bytes, back, fx.write_json)
        self.assertEqual(tree(back).keys(), tree(out).keys())
        self.assertEqual({k: v for k, v in tree(back).items() if k != 'BUNDLE.json'},
                         {k: v for k, v in tree(out).items() if k != 'BUNDLE.json'})
        self.assertTrue(mb.verify_bundle(back)['ok'])

    def test_rebuild_refuses_changed_server_bytes(self):
        d, out, _ = self.exported()
        files = fx.tmpdir('served_')
        for server_name, ckpt_name in mb.REGISTRY_NAMES.items():
            shutil.copyfile(d / ckpt_name, files / server_name)
        rt.flip_byte(files / 'map.posegraph')
        with self.assertRaises(mb.BundleError) as c:
            mb.from_registry(files, (d / 'manifest.json').read_bytes(), (d.parent / 'anchors' / (d.name + '.json')).read_bytes(),
                             fx.tmpdir('back_') / 'b', fx.write_json)
        self.assertEqual(c.exception.code, 'BUNDLE_SOURCE_NOT_VERIFIED')


if __name__ == '__main__':
    unittest.main(verbosity=2)
