"""원점 수정 단독(o1) 시험: 저장기의 정확한 3자리 반올림 값만 인정하고 다른 원점은 거부한다(오프라인)."""
import json
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_map_checkpoint as fx                                      # noqa: E402

core = fx.core


def grid(origin, stamp=1):
    g = fx.make_grid(stamp=stamp)
    return core.Grid(g.width, g.height, g.resolution, (origin[0], origin[1], 0.0), 'map', stamp, g.data, time.monotonic())


class RoundingSaver(fx.FakeSaver):
    shift = 0.0

    def save_raster(self, directory):
        r = super().save_raster(directory)
        g = self.history.latest()
        y = directory / 'map.yaml'
        old = 'origin: [%s, %s, 0]' % (g.origin[0], g.origin[1])
        text = y.read_text()
        assert old in text
        y.write_text(text.replace(old, 'origin: [%.10g, %.3g, 0]' % (float('%.3g' % g.origin[0]) + self.shift, g.origin[1])))
        return r


class OriginTest(fx._Base):
    def use(self, origin, shift=0.0):
        self.history = core.GridHistory()
        self.history.add(grid(origin))
        self.saver = RoundingSaver(self.history)
        self.saver.shift = shift
        self.cp = core.Checkpointer(self.store, self.saver, self.history, lambda: dict(self.ctx), self.scheduler,
                                    min_free_bytes=1024, log=self.logs.append)
        return self.cp.run_once('PERIODIC')

    def test_rule_positive_and_negative(self):
        for saved, observed in ((-16.5, -16.5315), (-10.2, -10.2349), (-0.0406, -0.040605), (-10.0, -9.9951), (123.0, 123.456)):
            self.assertTrue(core.origin_matches(saved, observed), (saved, observed))
        for saved, observed in ((-16.4, -16.5315), (-16.6, -16.5315), (-16.52, -16.5315), (16.5, -16.5315), (-10.25, -10.2349),
                                (-1.0, -1.02), (0.0, 0.2), (122.0, 123.456), (-16.5000001, -16.5315)):
            self.assertFalse(core.origin_matches(saved, observed), (saved, observed))

    def test_large_origin_confirms(self):
        for origin in ((-10.2349, -16.5315), (-16.5315, -3.0), (12.3456, 25.4321)):
            r = self.use(origin)
            self.assertEqual(r['status'], 'CONFIRMED', (origin, r))
            m = json.loads((Path(r['dir']) / 'manifest.json').read_text())
            self.assertEqual(m['frame']['origin'][:2], list(origin))
            self.assertEqual(m['schema'], 'limo.map_checkpoint/1')            # 이 제출은 schema를 바꾸지 않는다

    def test_other_origins_still_rejected(self):
        for origin, shift in (((-10.2349, -3.0), 0.1), ((-10.2349, -3.0), -0.02), ((-1.0, -0.75), 0.02), ((12.3456, 1.0), 0.1)):
            r = self.use(origin, shift)
            self.assertEqual((r['status'], r.get('code')), ('FAILED', 'RASTER_MISMATCH'), (origin, shift, r))


if __name__ == '__main__':
    unittest.main(verbosity=2)
