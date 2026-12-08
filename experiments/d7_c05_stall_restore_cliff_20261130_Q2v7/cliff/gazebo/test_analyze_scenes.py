"""analyze_scenes.verdict 오프라인 시험."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_scenes as a                                            # noqa: E402


class VerdictTest(unittest.TestCase):
    def frames(self, n, state, cls, t0=0.0):
        return [(t0 + 0.1 * i, state, cls) for i in range(n)]

    def test_rules(self):
        ok = a.verdict(self.frames(100, 'CLIFF_CANDIDATE', 'X'), 'CLIFF_CANDIDATE', ['X'], False)
        self.assertEqual((ok['result'], ok['frames']), ('PASS', 70))
        self.assertEqual(a.verdict(self.frames(40, 'UNKNOWN', 'X'), 'UNKNOWN', ['X'], False)['result'], 'UNCERTAIN')
        self.assertEqual(a.verdict([], 'UNKNOWN', ['X'], False)['result'], 'UNCERTAIN')
        wrong = self.frames(100, 'UNKNOWN', 'X')
        self.assertEqual(a.verdict(wrong, 'CLIFF_CANDIDATE', ['X'], False)['result'], 'FAIL')
        mixed = self.frames(100, 'CLIFF_CANDIDATE', 'X') + [(10.05, 'GROUND_OBSERVED', 'FLOOR')]
        r = a.verdict(mixed, 'CLIFF_CANDIDATE', ['X'], False)
        self.assertEqual((r['result'], r['ground_observed_on_hazard_scene']), ('FAIL', 1))
        self.assertEqual(a.verdict(self.frames(100, 'GROUND_OBSERVED', 'FLOOR'), 'GROUND_OBSERVED', ['FLOOR'], True)['result'], 'PASS')
        bad_class = self.frames(100, 'CLIFF_CANDIDATE', 'Y')
        self.assertEqual(a.verdict(bad_class, 'CLIFF_CANDIDATE', ['X'], False)['result'], 'FAIL')


if __name__ == '__main__':
    unittest.main(verbosity=2)
