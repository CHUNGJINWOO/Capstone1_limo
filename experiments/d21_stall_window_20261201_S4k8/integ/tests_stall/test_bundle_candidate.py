"""[후보 12-01] v6h와 STALL 후보 묶음(v6s1)의 시작 스크립트를 비교한다. 로봇·네트워크·실제 키·ros2 launch 없음.

사용: EDGE_TEST_DIR=<빈 폴더> python3 -s -B test_bundle_candidate.py <v6h 묶음> <v6s1 묶음>
가짜 HOME·가짜 ros2 실행기는 integ/tests_v6h/test_bundle_tools.py의 것을 쓴다.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests_v6h'))
H, C = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
import test_bundle_tools as T  # noqa: E402  (argv 두 개를 읽어 G·H로 둔다)

SPLIT = T.SPLIT
SETS = dict(T.NO_ROLL, roll=dict(SPLIT, D5_CAMERA_ROLL='0.02'))


class Candidate(unittest.TestCase):
    def test_unset_is_identical_to_v6h(self):
        for label, env in SETS.items():
            with self.subTest(label):
                h, c = T.start(H, **env), T.start(C, **env)
                self.assertEqual((h[0], c[0]), (0, 0), c[4][-600:])
                self.assertIsNotNone(c[1])
                self.assertEqual(h[1:4], c[1:4])

    def test_opt_in_adds_only_the_window(self):
        base = T.start(C, **SPLIT)
        for value in ('0', '0.8'):
            r = T.start(C, **dict(SPLIT, D5_STALL_WINDOW=value))
            self.assertEqual(r[0], 0, r[4][-600:])
            self.assertEqual([a for a in r[1] if a != 'stall_window_sec:=' + value], base[1])
            self.assertIn('stall_window_sec:=' + value, r[1])
            self.assertIn('stall_window_sec:=' + value, r[2])

    def test_untested_values_refused(self):
        for bad in ('0.5', '1.0', '2', '-0.8', 'abc', '0.8 '):
            with self.subTest(bad):
                r = T.start(C, D5_STALL_WINDOW=bad)
                self.assertNotEqual(r[0], 0)
                self.assertIsNone(r[1])

    def test_v6h_has_no_such_option(self):
        r = T.start(H, D5_STALL_WINDOW='0.8')
        self.assertEqual(r[0], 0)
        self.assertFalse([a for a in r[1] if a.startswith('stall_window')])      # 알려진 차이: v6h는 조용히 무시한다


if __name__ == '__main__':
    unittest.main(argv=sys.argv[:1])
