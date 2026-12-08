"""통합 지도 판정·병합 단위 시험(ROS 없이). 실행: python3 -s -B tests/depth/test_depth_map.py"""
import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'candidate/central'))
import depth_map_core as core  # noqa: E402
import depth_map_tool as tool  # noqa: E402

# 카메라: map 원점 위 0.175 m, +x를 본다. p_cam = R @ p_map + t (광학: x 오른쪽=-y, y 아래=-z, z 전방=x)
R = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)
T = -R @ np.array([0.0, 0.0, 0.175])


def cluster(x, y, z=0.05, n=5):
    return np.array([[x + 0.001 * i, y, z] for i in range(n)])


def feed(o, pts, times):
    for t in times:
        rng = np.full(len(pts), 1.0)
        o.add_frame(t, pts, rng)


def to_cam(p):
    return np.asarray(p) @ R.T + T


class Core(unittest.TestCase):
    def verdict(self, o):
        v = set(o.verdicts().values())
        self.assertEqual(len(o.cells), 1)
        return v.pop()

    def test_accept_static(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.5, 1.2])
        self.assertEqual(self.verdict(o), 'accept')

    def test_few_hits_and_short_span(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 2.0])
        self.assertEqual(self.verdict(o), 'few_hits')
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.2, 0.4])
        self.assertEqual(self.verdict(o), 'short_span')

    def test_single_point_noise_and_far_points_ignored(self):
        o = core.Observations()
        o.add_frame(0.0, cluster(1.02, 0.02, n=1), [1.0])
        o.add_frame(0.0, cluster(3.02, 0.02), [3.0] * 5)
        self.assertEqual(o.cells, {})

    def test_seen_through_removes(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.5, 1.2])
        p = next(iter(o.cells.values())).point
        beyond = to_cam(p) * 1.5                     # 같은 방향, 더 먼 점
        for _ in range(core.MISS_LIMIT):
            self.assertEqual(o.see_through((R, T), beyond[None], set()), 1)
        self.assertEqual(self.verdict(o), 'seen_through_later')

    def test_still_there_or_not_observed_is_not_a_miss(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.5, 1.2])
        p = next(iter(o.cells.values())).point
        same, beyond = to_cam(p), to_cam(p) * 1.5
        self.assertEqual(o.see_through((R, T), np.array([beyond, same]), set()), 0)     # 같은 방향에 아직 보임
        self.assertEqual(o.see_through((R, T), to_cam([1.0, 0.8, 0.05])[None] * 1.5, set()), 0)   # 다른 방향
        self.assertEqual(o.see_through((R, T), np.full((3, 3), np.nan), set()), 0)       # 값 없음
        R_back = np.diag([-1.0, 1.0, -1.0]) @ R                                         # 뒤를 보는 카메라
        self.assertEqual(o.see_through((R_back, T), beyond[None], set()), 0)
        self.assertEqual(self.verdict(o), 'accept')

    def test_new_hit_resets_miss_and_pass(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.5, 1.2])
        c = next(iter(o.cells.values()))
        o.robot_at(1.02, 0.02)
        self.assertEqual(self.verdict(o), 'robot_passed')
        c.misses = 5
        feed(o, cluster(1.02, 0.02), [3.0])
        self.assertEqual(self.verdict(o), 'accept')

    def test_json_roundtrip(self):
        o = core.Observations()
        feed(o, cluster(1.02, 0.02), [0.0, 0.5, 1.2])
        back = core.Observations.from_json(json.loads(json.dumps(o.to_json())))
        self.assertEqual(back.verdicts(), o.verdicts())
        self.assertEqual(back.frames, 3)


class Merge(unittest.TestCase):
    def setUp(self):
        # 40x40, 0.05 m, 원점 (0,-1). 왼쪽 절반 자유, 오른쪽 미지, x=0.5 세로 벽
        self.img = np.full((40, 40), core.FREE, np.uint8)
        self.img[:, 30:] = core.UNKNOWN
        self.img[:, 10] = core.OCC
        self.o = core.Observations()
        for x, y in ((1.02, 0.02), (1.72, 0.02), (0.52, 0.02), (0.56, 0.32), (5.0, 0.0)):
            feed(self.o, cluster(x, y), [0.0, 0.5, 1.2])

    def test_only_free_or_unknown_become_occupied(self):
        out, counts, added = core.merge(self.img, (0.0, -1.0), 0.05, self.o)
        changed = out != self.img
        self.assertTrue((out[changed] == core.OCC).all())
        self.assertEqual((counts['added_from_free'], counts['added_from_unknown']), (1, 1))
        self.assertEqual(counts['already_occupied'], 1)
        self.assertEqual(counts['next_to_occupied'], 1)
        self.assertEqual(counts['outside_map'], 1)
        self.assertIn((39 - 20, 20), added)               # y=0.02 → 아래에서 20번째 행
        self.assertEqual(int(changed.sum()), 2)           # 팽창 없음: 관측 칸만

    def test_non_trinary_rejected(self):
        self.img[0, 0] = 128
        with self.assertRaises(ValueError):
            core.merge(self.img, (0.0, -1.0), 0.05, self.o)

    def test_tool_outputs_and_original_untouched(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / 'm.pgm').write_bytes(b'P5\n# c\n40 40\n255\n' + self.img.tobytes())
            (d / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [0.0, -1.0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
            (d / 'obs.json').write_text(json.dumps(dict(self.o.to_json(), sim_time=True, stats={})))
            before = {p.name: p.read_bytes() for p in d.iterdir()}
            argv = ['merge', '--obs', str(d / 'obs.json'), '--map', str(d / 'm.yaml'), '--out', str(d / 'res'), '--site', 'sim']
            self.assertEqual(tool.main(argv), 0)
            out = d / 'res/merged/m_dm'
            meta = yaml.safe_load((out / 'map.yaml').read_text())
            self.assertEqual((meta['image'], meta['free_thresh'], meta['negate'], meta['mode']), ('map.pgm', 0.196, 0, 'trinary'))
            self.assertEqual(meta['origin'], [0.0, -1.0, 0.0])
            img = core.read_pgm((out / 'map.pgm').read_bytes())
            self.assertEqual(img.shape, (40, 40))
            self.assertTrue(set(np.unique(img)) <= {0, 205, 254})
            prov = json.loads((out / 'provenance.json').read_text())
            self.assertEqual(prov['added_cells'], 2)
            self.assertFalse(prov['alignment_warning'])
            self.assertEqual({p.name: p.read_bytes() for p in d.iterdir() if p.is_file()}, before)
            (d / 'jump.json').write_text(json.dumps(dict(self.o.to_json(), sim_time=True, stats={'map_to_odom_max_step_m': 0.9})))
            self.assertEqual(tool.main(['merge', '--obs', str(d / 'jump.json'), '--map', str(d / 'm.yaml'), '--out', str(d / 'r3'), '--site', 'sim']), 0)
            self.assertTrue(json.loads((d / 'r3/merged/m_dm/provenance.json').read_text())['alignment_warning'])
            with self.assertRaises(FileExistsError):
                tool.main(argv)                                   # 덮어쓰기 거부
            with self.assertRaises(SystemExit):
                tool.main(argv[:-1] + ['real'])                   # sim 관측을 실차로 표시하지 않음
            (d / 'empty.json').write_text(json.dumps(dict(core.Observations().to_json(), sim_time=True)))
            with self.assertRaises(SystemExit):
                tool.main(['merge', '--obs', str(d / 'empty.json'), '--map', str(d / 'm.yaml'), '--out', str(d / 'r2'), '--site', 'sim'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
