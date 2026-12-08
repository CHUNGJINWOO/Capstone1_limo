"""시작 준비 상태 판정(순수 함수, 'unit'). 실제 DDS·launch 가드는 여기 없다."""
import sys
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
sys.path.insert(0, str(CAND / 'central'))
import depth_delivery as dd                                       # noqa: E402


class StartTest(unittest.TestCase):
    def test_late_clock_waits_blocked_then_bounded(self):
        self.assertEqual(dd.evaluate(8.6, 0.0, None, None), (False, 'WAIT_EDGE_SESSION', False))
        self.assertEqual(dd.evaluate(30.0, 0.0, None, None), (False, 'WAIT_EDGE_SESSION', False))
        self.assertEqual(dd.evaluate(30.1, 0.0, None, None), (False, 'DEPTH_DELIVERY_SESSION_TIMEOUT', True))

    def test_depth_deadline_starts_at_session_open(self):
        self.assertEqual(dd.evaluate(16.0, 0.0, 8.6, None), (False, 'WAIT_DEPTH', False))
        self.assertEqual(dd.evaluate(16.7, 0.0, 8.6, None), (False, 'DEPTH_DELIVERY_STARTUP_TIMEOUT', True))

    def test_ready_and_stale_unchanged(self):
        self.assertEqual(dd.evaluate(10.0, 0.0, 8.6, 9.5), (True, None, False))
        self.assertEqual(dd.evaluate(10.8, 0.0, 8.6, 9.5), (False, 'DEPTH_DELIVERY_STALE', True))

    def test_latched_fault_does_not_wait(self):
        for opened in (None, 3.0):
            self.assertEqual(dd.evaluate(4.0, 0.0, opened, None, 'CENTRAL_WALL_STEP_JUMP'),
                             (False, 'DEPTH_DELIVERY_CLOCK_LATCHED', True))
        # 첫 점군 뒤의 판정은 래치 인자와 무관하게 기존과 같다(운행 중 대응은 시계 게이트·Fence가 한다).
        self.assertEqual(dd.evaluate(10.0, 0.0, 8.6, 9.5, 'X'), (True, None, False))

    def test_never_ready_without_depth(self):
        for now in (0.0, 5.0, 29.0, 100.0):
            for opened in (None, 1.0):
                self.assertFalse(dd.evaluate(now, 0.0, opened, None)[0])


if __name__ == '__main__':
    unittest.main()
