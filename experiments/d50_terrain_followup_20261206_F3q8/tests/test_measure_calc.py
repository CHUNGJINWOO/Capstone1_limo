#!/usr/bin/env python3
"""[d50] 실측 계산기 단위 시험(합성 값). 계산식만 확인하며 어떤 실측도 대신하지 않는다."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import measure_calc as C  # noqa: E402


class Calc(unittest.TestCase):
    def test_empty_sheet_reports_unmeasured(self):
        lines = C.report(C.load(HERE / 'docs/measurement_sheet.csv'))
        self.assertTrue(all('미측정' in s for s in lines))

    def test_flat_underbody_breakover(self):
        angle, x = C.breakover_deg([(50, 24), (100, 24), (150, 24)], 200, 45)
        self.assertAlmostEqual(angle, 2 * math.degrees(math.atan(24 / 100)), places=3)
        self.assertEqual(x, 100)

    def test_ramp_profile(self):
        pts = [(s, min(max(s, 0), 240) * math.tan(math.radians(6))) for s in range(-200, 401, 40)]
        slope, step = C.profile_stats(pts, 200)
        self.assertAlmostEqual(slope, 6.0, places=2)
        self.assertAlmostEqual(step, 200 * math.tan(math.radians(6)), places=2)

    def test_nonfinite_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 's.csv'
            p.write_text('id,item,unit,value1,value2,value3\nH1,x,mm,nan,,\n')
            with self.assertRaises(ValueError):
                C.load(p)


if __name__ == '__main__':
    unittest.main()
