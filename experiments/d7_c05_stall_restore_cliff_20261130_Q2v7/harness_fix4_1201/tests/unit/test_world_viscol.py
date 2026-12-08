"""시험 월드 사본(충돌 = 보이는 형상)과 run별 월드 인식의 확인(ROS·Gazebo 서버 없음).
실행: D5_TEST_TMP=<임시 폴더> python3 -s -B tests/unit/test_world_viscol.py   (임시 파일은 지우지 않는다)"""
import copy
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
VC = ROOT.parent / 'world_viscol_1201'
sys.path.insert(0, str(ROOT / 'tests/gazebo'))
sys.path.insert(0, str(VC))
import geom2d as G  # noqa: E402
import make_world_vc as MK  # noqa: E402
import world_geom as W  # noqa: E402

REPO = next(p for p in ROOT.parents if (p / 'capstone_ws').is_dir())
ORIGINAL = REPO / W.DEFAULT_WORLD
COPY = VC / 'sim' / MK.WORLD_OUT
RMF = Path.home() / 'rmf_demos_humble'
ORIGIN = (10.09, -6.98, 0.0)

SDF = '''<?xml version="1.0"?><sdf version="1.6"><model name="M"><static>true</static><link name="body">
<visual name="v"><geometry><mesh><uri>model://M/meshes/M.obj</uri></mesh></geometry></visual>
<collision name="c">{extra}<geometry><mesh><uri>model://M/meshes/M_Col.obj</uri></mesh></geometry></collision>
</link></model></sdf>'''


def tmp():
    return Path(tempfile.mkdtemp(prefix='viscol_', dir=os.environ.get('D5_TEST_TMP') or None))


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def visual_objects(path):
    """원래 월드를 visual 형상으로 읽는다."""
    original = W._model_triangles

    def visuals(model, base, dirs, meshes):
        clone = copy.deepcopy(model)
        for link in clone.findall('link'):
            for col in link.findall('collision'):
                link.remove(col)
            for vis in link.findall('visual'):
                vis.tag = 'collision'
        return original(clone, base, dirs, meshes)

    W._model_triangles = visuals
    try:
        return W.load_world(path, REPO)
    finally:
        W._model_triangles = original


class Builder(unittest.TestCase):
    def test_swaps_only_collision_uri(self):
        root = ET.fromstring(MK.model_sdf(SDF.format(extra=''), 'M'))
        self.assertEqual(root.find('model').get('name'), 'M_vc')
        self.assertEqual(root.find('model/link/collision/geometry/mesh/uri').text, 'model://M/meshes/M.obj')
        self.assertEqual(root.find('model/link/visual/geometry/mesh/uri').text, 'model://M/meshes/M.obj')

    def test_rejects_unexpected_layout(self):
        with self.assertRaises(ValueError):
            MK.model_sdf(SDF.format(extra='<pose>0 0 1 0 0 0</pose>'), 'M')
        with self.assertRaises(ValueError):
            MK.model_sdf(SDF.format(extra='').replace('</link>', '<collision name="c2"/></link>'), 'M')
        with self.assertRaises(ValueError):
            MK.world_text('<uri>model://AdjTable</uri>')

    def test_refuses_existing_output(self):
        with self.assertRaises(SystemExit):
            MK.build(tmp(), REPO)


@unittest.skipUnless(RMF.is_dir() and COPY.is_file(), '월드 자료 없음')
class GeneratedWorld(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.new = W.load_world(COPY, REPO)
        cls.old = W.load_world(ORIGINAL, REPO)
        cls.vis = visual_objects(ORIGINAL)
        cls.model_of = {i.findtext('name'): i.findtext('uri').split('//')[1]
                        for i in ET.parse(ORIGINAL).getroot().find('world').findall('include')}

    def test_only_uri_lines_differ(self):
        a, b = ORIGINAL.read_text().split('\n'), COPY.read_text().split('\n')
        self.assertEqual(len(a), len(b))
        diff = [(x, y) for x, y in zip(a, b) if x != y]
        self.assertEqual(len(diff), 52)
        for x, y in diff:
            self.assertEqual(y, x.replace('</uri>', '_vc</uri>'))

    def test_changed_collision_equals_visual_and_others_unchanged(self):
        self.assertEqual(set(self.new['objects']), set(self.old['objects']))
        changed = 0
        for name, tris in self.new['objects'].items():
            if self.model_of.get(name) in MK.CHANGE:
                want = self.vis['objects'][name]
                changed += 1
            else:
                want = self.old['objects'][name]
            self.assertEqual(tris.shape, want.shape, name)
            np.testing.assert_allclose(tris, want, atol=1e-9, err_msg=name)
        self.assertEqual(changed, 52)

    def test_lidar_height_collision_matches_visible(self):
        # 바꾸지 않은 모델(BigCubicle 등)은 collision과 visual의 삼각형 나눔이 달라 선분이 같지 않다. 그래서 선분 목록이 아니라
        # **모양**을 본다: 한쪽 단면 위의 점은 다른 쪽 단면에서 2 cm 안에 있어야 한다(물체별).
        z = (0.160, 0.162)
        new, new_names = W.band_segments(self.new, ORIGIN, *z)
        vis, vis_names = W.band_segments(self.vis, ORIGIN, *z)
        self.assertEqual(set(new_names), set(vis_names) - set(self.new_missing()))

        def far(a, b):
            """a의 선분 위 점 가운데 b에서 2 cm 넘게 먼 점의 비율."""
            pts = np.concatenate([r[:2] + (r[2:] - r[:2]) * np.linspace(0, 1, 21)[:, None] for r in a])
            d, e = b[:, 2:] - b[:, :2], pts[:, None, :] - b[None, :, :2]
            length2 = (d * d).sum(1)
            t = np.clip((e * d[None]).sum(2) / np.where(length2 > 0, length2, 1), 0, 1)
            return float((np.sqrt(((e - t[..., None] * d[None]) ** 2).sum(2)).min(1) > 0.02).mean())

        for name in sorted(set(new_names)):
            a, b = new[new_names == name], vis[vis_names == name]
            self.assertLess(far(a, b), 0.01, name + ' 충돌에만 있음')
            self.assertLess(far(b, a), 0.01, name + ' 보이는 데만 있음')

    def new_missing(self):
        """보이는 형상만 있고 충돌 형상이 없는 물체(원래 월드도 같다)."""
        return [n for n in self.vis['objects'] if n not in self.old['objects']]

    def test_spawn_is_free(self):
        segs = W.band_segments(self.new, ORIGIN, 0.005, 0.251)[0]
        for outline in G.OUTLINES.values():
            self.assertGreater(G.distances(segs, 0.0, 0.0, 0.0, outline).min(), 0.05)

    def test_sources_recorded(self):
        import json
        s = json.loads((VC / 'sim/SOURCES.json').read_text())
        self.assertEqual(s['world']['sha256'], sha(ORIGINAL))
        for name, entry in s['models'].items():
            self.assertEqual(entry['model_sdf_sha256'], sha(RMF / 'models' / name / 'model.sdf'))


class RunWorld(unittest.TestCase):
    def run_dir(self, text=None):
        d = tmp()
        if text is not None:
            (d / 'env.txt').write_text(text)
        return d

    def test_default_without_record(self):
        for text in (None, 'run=x\nscan220=1\n'):
            self.assertEqual(W.run_world_path(self.run_dir(text), REPO), REPO / W.DEFAULT_WORLD)

    def test_recorded_world_and_failures(self):
        world = tmp() / 'w.world'
        world.write_text('<sdf/>')
        line = 'gz_world=%s gz_world_sha256=%s\n' % (world, sha(world))
        self.assertEqual(W.run_world_path(self.run_dir('a\n' + line + 'b\n'), REPO), world)
        for text in ('gz_world=%s\n' % world, line.replace(sha(world), '0' * 64),
                     line + 'gz_world=/x gz_world_sha256=%s\n' % ('1' * 64), 'gz_world=/none gz_world_sha256=%s\n' % ('1' * 64)):
            with self.assertRaises(ValueError, msg=text):
                W.run_world_path(self.run_dir(text), REPO)

    def test_worlds_cache_per_run(self):
        if not (RMF.is_dir() and COPY.is_file()):
            self.skipTest('월드 자료 없음')
        worlds = W.Worlds(REPO)
        old = worlds.for_run(self.run_dir())
        new = worlds.for_run(self.run_dir('gz_world=%s gz_world_sha256=%s\n' % (COPY, sha(COPY))))
        self.assertNotEqual(old[0]['world_sha256'], new[0]['world_sha256'])
        self.assertIs(worlds.for_run(self.run_dir())[0], old[0])


class Launcher(unittest.TestCase):
    """run_once.sh의 거부 경로만 확인한다(거부는 시험 잠금·실행보다 앞이다). 사본의 run_gazebo.sh는 빈 대역이라 아무것도 띄우지 않는다."""

    def copy_tree(self):
        d = tmp()
        names = [l.split(None, 1)[1].strip() for l in (ROOT / 'HARNESS_SHA256').read_text().splitlines()]
        for n in names + ['verify_harness.py', 'HARNESS_SHA256']:
            (d / n).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / n, d / n)
        (d / 'tests/gazebo/run_gazebo.sh').write_text('#!/bin/sh\necho stub\n')
        return d

    def call(self, d, world):
        return subprocess.run(['bash', str(d / 'run_once.sh'), 'x1', 'long'], capture_output=True, text=True, timeout=60,
                              env=dict(os.environ, D5_GZ_WORLD=str(world)))

    def test_refuses_unsupported_launcher_and_missing_world(self):
        d = self.copy_tree()
        world = d / 'w.world'
        world.write_text('<sdf/>')
        for target, text in ((world, '받지 않는다'), (d / 'none.world', '파일 없음')):
            out = self.call(d, target)
            self.assertEqual(out.returncode, 5, out.stderr)
            self.assertIn(text, out.stderr)
            self.assertFalse((d / 'console').exists())

    def test_patched_launcher_passes_the_check_line(self):
        s = (ROOT / 'tests/gazebo/run_gazebo.sh').read_text()
        self.assertIn('export GZ_WORLD="$(realpath "$D5_GZ_WORLD")"', s)
        self.assertIn('echo "gz_world=$GZ_WORLD gz_world_sha256=', s)
        # 이름이 D5_로 시작해야 clean_env.sh의 허용 목록을 통과한다.
        allow = (ROOT.parent / 'reval_v85/tools/clean_env.sh').read_text()
        self.assertIn('D5_*) keep+=', allow)


if __name__ == '__main__':
    unittest.main(verbosity=2)
