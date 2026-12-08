"""후보 S2 'separated' 고장 주입(모형 시계, ROS 없음). 현행 'latest'와 같은 입력에서 비교한다."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_filters import CSV, MS, S, World            # noqa: E402
from separated import SeparatedMonitor                # noqa: E402


class Sep(World):
    def __init__(self):
        super().__init__('latest', monitor_cls=SeparatedMonitor)


def pair():
    a, b = World('latest'), Sep()
    for w in (a, b):
        w.theta = 0
    return a, b


class SeparatedTest(unittest.TestCase):
    def test_slow_link_correct_clock_passes_only_separated(self):
        a, b = pair()
        for w, want in ((a, False), (b, True)):
            for _ in range(10):
                d = w.cycle(up_ms=150, down_ms=3)
            self.assertEqual(d.ok, want, d.reason)

    def test_bias_invisible_to_chrony_caught_by_fast_probe_and_latched(self):
        a, b = pair()
        a.theta = b.theta = 30 * MS            # 시작부터 30 ms(벽시각 점프 검사에 걸리지 않음), chrony는 모름
        self.assertFalse(a.cycle(up_ms=1, down_ms=1).ok)
        d = b.cycle(up_ms=1, down_ms=1)
        self.assertFalse(d.ok); self.assertEqual(b.m.latched_fault, 'CLOCK_PROBE_CHRONY_CONTRADICT')
        self.assertFalse(b.cycle(up_ms=100, down_ms=100).ok)          # 래치 유지

    def test_known_gap_bias_with_only_slow_probes_passes_separated(self):
        a, b = pair()
        a.theta = b.theta = 30 * MS
        for _ in range(20):
            da, db = a.cycle(up_ms=60, down_ms=60), b.cycle(up_ms=60, down_ms=60)
        self.assertFalse(da.ok)
        self.assertTrue(db.ok, '알려진 한계: 느린 프로브만 있으면 30 ms 오차를 잡지 못한다')

    def test_wall_step_latched_by_jump_check_in_both(self):
        for w in pair():
            for _ in range(5):
                w.cycle(up_ms=60, down_ms=60)
            w.step_edge(30, visible=False)
            for _ in range(3):
                d = w.cycle(up_ms=60, down_ms=60)
            self.assertFalse(d.ok, d.reason)
            self.assertIsNotNone(w.m.latched_fault, d.reason)

    def test_chrony_bound_over_limit_blocks(self):
        # B는 Edge의 root delay가 Central보다 늘어난 만큼 커진다(두 호스트에 같은 값을 주면 B≈0). Edge만 +50 ms.
        b = Sep(); b.theta = 0
        import test_filters as T
        slow = T.CSV.replace('0.001000000,0.000300000', '0.051000000,0.000300000')
        for _ in range(4):
            b.t += S // 2
            b.k += 1
            for role, upd, csv in (('central', b.m.update_central, T.CSV), ('edge', b.m.update_edge_health, slow)):
                upd({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': b.k, 'wall_ns': b.t,
                     'mono_ns': b.t, 'boottime_ns': b.t, 'chrony_csv': csv % (b.t / 1e9 - 1)}, b.t)
            b.probe(up_ms=1, down_ms=1)
            d = b.m.evaluate(b.t)
        self.assertFalse(d.ok); self.assertEqual(d.reason, 'CLOCK_OFFSET_EXCEEDS_LIMIT', d.reason)
        self.assertGreater(d.chrony_worst_ns, 20 * MS)

    def test_outage_expires_in_both(self):
        for w in pair():
            for _ in range(5):
                w.cycle(up_ms=2, down_ms=2)
            for _ in range(6):                  # 상태 보고만 오고 프로브 응답이 끊김(3 s)
                w.t += S // 2; w.health()
            d = w.m.evaluate(w.t)
            self.assertFalse(d.ok); self.assertEqual(d.reason, 'CLOCK_PROBE_EXPIRED')

    def test_replayed_reply_rejected(self):
        b = Sep(); b.theta = 0
        b.cycle(up_ms=2, down_ms=2)
        self.assertIsNotNone(b.m.on_probe_reply(b.last_reply, b.t, b.t))


if __name__ == '__main__':
    unittest.main()
