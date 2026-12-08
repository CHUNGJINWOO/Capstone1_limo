"""원점 3자리 반올림 규칙의 경계와 모호성(2026-11-30 Claude-03 검토 반영). 오프라인(합성 PGM·YAML).

  - 0.01 m 이내(기존 조건)는 크기와 무관하게 인정한다.
  - 반올림 값 추가 허용은 관측 원점 절댓값 100 m 미만에서만. 경계 99.94·99.96·100.4와 음수.
  - 반올림으로만 일치하는 후보가 있고 원점이 서로 다른(축별 차이 > 1e-6 m) 후보가 둘 이상이면 거부(RASTER_ORIGIN_AMBIGUOUS).
  - NaN·Inf 거부, -0.0·음수, 한 축만 다른 경우, yaw는 비교하지 않음(기존 동작), 연속 실패 보고와 마지막 확정본 보존.
"""
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_map_checkpoint as fx                                      # noqa: E402

core = fx.core


def grid(ox, oy=-3.0, stamp=1, seed=0):
    g = fx.make_grid(seed=seed, stamp=stamp)
    return core.Grid(g.width, g.height, g.resolution, (ox, oy, 0.0), 'map', stamp, g.data, time.monotonic())


class BoundaryTest(unittest.TestCase):
    def test_rounded_acceptance_only_below_100m(self):
        for saved, observed in ((99.9, 99.94), (100.0, 99.96), (-99.9, -99.94), (-100.0, -99.96), (-16.5, -16.5315),
                                (100.0, 100.004), (-100.0, -100.009), (123.456, 123.456), (123.451, 123.456)):
            self.assertTrue(core.origin_matches(saved, observed), (saved, observed))
        for saved, observed in ((100.0, 100.4), (-100.0, -100.4), (101.0, 100.6), (123.0, 123.456), (-123.0, -123.456),
                                (1000.0, 1000.4), (100.0, 100.02), (99.8, 99.94), (100.0, 99.94), (-99.9, 99.94)):
            self.assertFalse(core.origin_matches(saved, observed), (saved, observed))


class SelectionTest(unittest.TestCase):
    def saved(self, yaml_x, content, oy=-3.0):
        d = fx.tmpdir('origin_sel_')
        fx.write_map(d, content)
        y = d / 'map.yaml'
        old = 'origin: [%s, %s, 0]' % (content.origin[0], content.origin[1])
        text = y.read_text()
        assert old in text
        y.write_text(text.replace(old, 'origin: [%s, %s, 0]' % (yaml_x, oy)))
        return d

    def code(self, d, candidates):
        try:
            return core.verify_raster(d, candidates)
        except core.CheckpointError as exc:
            return exc.code

    def test_single_candidate_ok(self):
        g = grid(-16.5315)
        self.assertIs(self.code(self.saved('-16.5', g), [g]), g)

    def test_two_different_origins_with_same_rounding_rejected(self):
        a, b = grid(-16.47, stamp=1), grid(-16.53, stamp=2)
        d = self.saved('-16.5', a)
        for order in ([a, b], [b, a]):
            self.assertEqual(self.code(d, order), 'RASTER_ORIGIN_AMBIGUOUS')

    def test_exact_and_rounded_candidates_rejected(self):
        exact, rounded = grid(-16.495, stamp=1), grid(-16.47, stamp=2)
        d = self.saved('-16.5', exact)
        for order in ([exact, rounded], [rounded, exact]):
            self.assertEqual(self.code(d, order), 'RASTER_ORIGIN_AMBIGUOUS')

    def test_same_origin_versions_pick_latest(self):
        a, b = grid(-16.5315, stamp=1), grid(-16.5315, stamp=2)
        self.assertIs(self.code(self.saved('-16.5', a), [a, b]), b)

    def test_exact_only_candidates_keep_previous_behaviour(self):
        a, b = grid(-16.4995, stamp=1), grid(-16.5004, stamp=2)
        self.assertIs(self.code(self.saved('-16.5', a), [a, b]), b)

    def test_other_content_does_not_count(self):
        same, other = grid(-16.47, stamp=1, seed=0), grid(-16.53, stamp=2, seed=3)
        self.assertIs(self.code(self.saved('-16.5', same), [same, other]), same)

    def test_over_100m_rounded_rejected(self):
        g = grid(150.4)
        self.assertEqual(self.code(self.saved('150.0', g), [g]), 'RASTER_MISMATCH')
        exact = grid(150.004)
        self.assertIs(self.code(self.saved('150.0', exact), [exact]), exact)


class NonFiniteAndAxisTest(unittest.TestCase):
    def test_non_finite_rejected(self):
        for saved, observed in ((float('nan'), 1.0), (1.0, float('nan')), (float('inf'), float('inf')), (float('-inf'), -5.0),
                                (float('nan'), float('nan'))):
            self.assertFalse(core.origin_matches(saved, observed), (saved, observed))

    def test_negative_zero_and_negative(self):
        self.assertTrue(core.origin_matches(0.0, -0.0))
        self.assertTrue(core.origin_matches(-0.0, 0.004))
        self.assertTrue(core.origin_matches(-16.5, -16.5315))
        self.assertFalse(core.origin_matches(16.5, -16.5315))


class AxisAndSpreadTest(SelectionTest):
    def test_only_y_differs_is_also_ambiguous(self):
        a, b = grid(-3.0, -16.47, stamp=1), grid(-3.0, -16.53, stamp=2)
        d = self.saved('-3', a, oy=-16.5)
        self.assertEqual(self.code(d, [a, b]), 'RASTER_ORIGIN_AMBIGUOUS')

    def test_yaml_nan_origin_rejected(self):
        g = grid(-16.5315)
        for bad in ('.nan', '.inf'):
            self.assertEqual(self.code(self.saved(bad, g), [g]), 'RASTER_MISMATCH')

    def test_spread_tolerance_is_absolute(self):
        """같은 원점의 기준은 축별 차이 1e-6 m 이하(소수 자리 반올림이 아님)."""
        base = -16.5315000
        near = grid(base, stamp=1), grid(base + 9e-7, stamp=2)                # 6자리 반올림이면 갈라질 수 있는 값
        self.assertIs(self.code(self.saved('-16.5', near[0]), list(near)), near[1])
        far = grid(base, stamp=1), grid(base + 2e-6, stamp=2)
        self.assertEqual(self.code(self.saved('-16.5', far[0]), list(far)), 'RASTER_ORIGIN_AMBIGUOUS')

    def test_yaw_not_compared_as_before(self):
        g = grid(-16.5315)
        turned = core.Grid(g.width, g.height, g.resolution, (g.origin[0], g.origin[1], 0.3), 'map', 2, g.data, g.received_mono)
        self.assertIs(self.code(self.saved('-16.5', g), [turned]), turned)


class RepeatedFailureTest(fx._Base):
    def test_consecutive_failures_reported_and_last_confirmed_kept(self):
        good = self.good()
        latest = (self.root / 'LATEST.json').read_bytes()
        a, b = grid(-16.47, stamp=5), grid(-16.53, stamp=6)
        real = self.saver.save_raster

        def ambiguous(directory):
            self.history.add(a)
            out = real(directory)
            y = directory / 'map.yaml'
            y.write_text(y.read_text().replace('origin: [%s, %s, 0]' % (a.origin[0], a.origin[1]), 'origin: [-16.5, -3, 0]'))
            self.history.add(b)
            return out
        self.saver.save_raster = ambiguous
        results = []
        for _ in range(3):
            self.history = core.GridHistory()
            self.history.add(a)
            self.saver.history = self.history
            self.cp.history = self.history
            results.append(self.cp.run_once('PERIODIC'))
        self.assertEqual([r['code'] for r in results], ['RASTER_ORIGIN_AMBIGUOUS'] * 3, results)
        self.assertEqual([r['consecutive_failures'] for r in results], [1, 2, 3])
        self.assertEqual({r['last_confirmed_dir'] for r in results}, {str(good)})
        self.assertEqual((self.root / 'LATEST.json').read_bytes(), latest)
        self.assertEqual(self.store.latest_valid()[0], good)
        self.saver.save_raster = real
        r = self.cp.run_once('PERIODIC')
        self.assertEqual((r['status'], r['consecutive_failures'], r['last_confirmed_dir']), ('CONFIRMED', 0, r['dir']))


if __name__ == '__main__':
    unittest.main(verbosity=2)
