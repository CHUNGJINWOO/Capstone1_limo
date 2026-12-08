"""map_saver의 원점 3자리 반올림과 체크포인트·복구 검증(오프라인). 11-30 s3 실측(-16.5315 → -16.5)의 합성 재현.

실행: python3 -s -B test_origin_rounding.py   (ROS source 뒤 — fixture import)
"""
import json
import sys
import time
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_restore_core as rt                                        # noqa: E402

fx, core, restore = rt.fx, rt.core, rt.restore


def grid(origin, seed=0, stamp=1):
    g = fx.make_grid(seed=seed, stamp=stamp)
    return core.Grid(g.width, g.height, g.resolution, (origin[0], origin[1], 0.0), 'map', stamp, g.data, time.monotonic())


class RoundingSaver(fx.FakeSaver):
    """실제 map_saver처럼 YAML 원점을 유효숫자 3자리로 쓴다."""

    def save_raster(self, directory):
        r = super().save_raster(directory)
        y = directory / 'map.yaml'
        g = self.history.latest()
        text = y.read_text().replace('origin: [%s, %s, 0]' % (g.origin[0], g.origin[1]),
                                     'origin: [%.3g, %.3g, 0]' % (g.origin[0], g.origin[1]))
        assert 'origin: [%.3g' % g.origin[0] in text
        y.write_text(text)
        return r


class _Rounded(rt._Restore):
    ORIGIN = (-10.2349, -16.5315)

    def setUp(self):
        super().setUp()
        self.history = core.GridHistory()
        self.history.add(grid(self.ORIGIN))
        self.saver = RoundingSaver(self.history)
        self.cp = core.Checkpointer(self.store, self.saver, self.history, lambda: dict(self.ctx), self.scheduler,
                                    min_free_bytes=1024, log=self.logs.append)


class OriginTest(_Rounded):
    def test_rule(self):
        self.assertTrue(core.origin_matches(-16.5, -16.5315))
        self.assertTrue(core.origin_matches(-0.0406, -0.040605))
        self.assertTrue(core.origin_matches(-10.0, -9.9951))
        for saved, observed in ((-16.4, -16.5315), (-16.6, -16.5315), (-10.25, -10.2349), (0.0, 0.2), (-16.52, -16.5315)):
            self.assertFalse(core.origin_matches(saved, observed), (saved, observed))

    def test_large_origin_checkpoint_confirms_and_records_error(self):
        d = self.make()
        m = json.loads((d / 'manifest.json').read_text())
        self.assertAlmostEqual(m['integrity']['yaml_origin_error_m'], 0.0349, places=4)
        self.assertEqual(m['frame']['origin'][:2], list(self.ORIGIN))
        core.CheckpointStore.verify(d)
        r = self.report(d)
        self.assertEqual(r.status['raster'], 'OK')
        self.assertTrue(r.graph_load_permitted)

    def test_restore_verified_against_observed_origin(self):
        r = self.report(self.make())
        obs = self.observation(r)
        obs.grid = rt.grid_with(obs.grid, origin=(self.ORIGIN[0], self.ORIGIN[1], 0.0))
        v = restore.judge(r, obs)
        self.assertEqual((v['verdict'], v['metrics']['agreement']['same_fraction']), (restore.VERIFIED, 1.0), v)
        obs.grid = rt.grid_with(obs.grid, origin=(-10.2, -16.5, 0.0))     # 반올림 원점으로 복구되면 불일치
        self.assertIn('ORIGIN_MISMATCH', restore.judge(r, obs)['reasons'])

    def test_wrong_yaml_origin_still_rejected(self):
        real = self.saver.save_raster

        def shifted(directory):
            out = real(directory)
            y = directory / 'map.yaml'
            y.write_text(y.read_text().replace('-16.5,', '-16.3,'))
            return out
        self.saver.save_raster = shifted
        r = self.cp.run_once('PERIODIC')
        self.assertEqual((r['status'], r['code']), ('FAILED', 'RASTER_MISMATCH'), r)


if __name__ == '__main__':
    unittest.main(verbosity=2)
