"""interval_drift(창 15 s, 벽-raw 추적) 고장 주입 — 모형 시계. 'latest'와 같은 입력 비교. 알려진 거짓 통과 조건도 시험으로 남긴다."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_filters import MS, S, World            # noqa: E402


def pair():
    a, b = World('latest'), World('interval_drift')
    a.theta = b.theta = 0
    return a, b


class IntervalDriftTest(unittest.TestCase):
    def test_slow_probes_after_fast_ones_pass_only_interval(self):
        a, b = pair()
        for w in (a, b):
            for _ in range(8):
                w.cycle(up_ms=2, down_ms=2)
            for _ in range(10):
                d = w.cycle(up_ms=120, down_ms=40)
            w.last = d
        self.assertFalse(a.last.ok)
        self.assertTrue(b.last.ok, b.last.reason)
        self.assertLessEqual(b.last.worst_abs_error_ns, 20 * MS)

    def test_no_fast_evidence_stays_blocked(self):
        a, b = pair()
        for _ in range(20):
            d = b.cycle(up_ms=120, down_ms=60)
        self.assertFalse(d.ok)

    def test_invisible_big_step_latched_by_jump_check(self):
        _, b = pair()
        for _ in range(8):
            b.cycle(up_ms=2, down_ms=2)
        b.step_edge(30, visible=False)
        for _ in range(3):
            d = b.cycle(up_ms=100, down_ms=100)
        self.assertFalse(d.ok)
        self.assertIsNotNone(b.m.latched_fault)

    def test_visible_adjustment_is_tracked_not_masked(self):
        _, b = pair()
        for _ in range(8):
            b.cycle(up_ms=2, down_ms=2)
        for _ in range(5):                          # chrony slew처럼 조금씩, raw 대비 보이는 조정 5 x 6 ms
            b.step_edge(6, visible=True)
            d = b.cycle(up_ms=100, down_ms=100)
        self.assertFalse(d.ok, '보이는 30 ms 조정을 옛 표본이 가리면 안 된다: %s %s' % (d.reason, d.worst_abs_error_ns))

    def test_known_gap_small_invisible_steps_masked_until_fast_probe(self):
        _, b = pair()
        for _ in range(8):
            b.cycle(up_ms=2, down_ms=2)
        for _ in range(4):                          # 점프 검사(10 ms) 아래의 raw 밖 오차가 쌓임: 합 32 ms
            b.step_edge(8, visible=False)
            d = b.cycle(up_ms=100, down_ms=100)
        self.assertTrue(d.ok, '알려진 한계(거짓 통과)가 사라졌으면 문서를 고친다: %s' % d.reason)
        d = b.cycle(up_ms=2, down_ms=2)             # 빠른 프로브 하나가 모순을 드러낸다
        self.assertFalse(d.ok)
        self.assertEqual(b.m.latched_fault, 'CLOCK_PROBE_INTERVALS_CONTRADICT')

    def test_central_adjust_during_exchange_discards_sample(self):
        _, b = pair()
        seq = [0, 8 * MS]
        b.m.central_adj_fn = lambda: seq.pop(0) if seq else 8 * MS
        b.t += S // 2; b.health(); b.probe(up_ms=2, down_ms=2)
        self.assertEqual(b.m.counts.get('probe_adjusted_during_exchange_central'), 1)
        self.assertEqual(len(b.m.samples), 0)

    def test_outage_expires(self):
        _, b = pair()
        for _ in range(8):
            b.cycle(up_ms=2, down_ms=2)
        for _ in range(6):
            b.t += S // 2; b.health()
        d = b.m.evaluate(b.t)
        self.assertEqual((d.ok, d.reason), (False, 'CLOCK_PROBE_EXPIRED'))


if __name__ == '__main__':
    unittest.main()
