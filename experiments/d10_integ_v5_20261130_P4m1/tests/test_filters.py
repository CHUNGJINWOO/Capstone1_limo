"""시계 후보(A 'latest' · B 'rfc8' · C 'interval' · C2 'interval2')의 판정 규칙 단위 시험. ROS 없음, 시각을 직접 준다."""
import importlib.util
import random
import sys
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate' / 'clock_sync'
ORIG = Path(__file__).resolve().parents[2] / 'd5_p03_clock_20261128_G4h1' / 'clock_sync'
sys.path.insert(0, str(CAND))
from filters import ADJ_GUARD_NS, MONITORS, read_adj                           # noqa: E402
from sync_monitor import CLOCK_LIMIT_NS, SyncConfig                            # noqa: E402

MS = 1_000_000
S = 1_000_000_000
T0 = 1_800_000_000 * S
CSV = '7F7F0101,,10,%.6f,0.000000000,+0.000000000,0.000050000,0.000,+0.000,0.100,0.001000000,0.000300000,8.0,Normal'


def load_original():
    """원본 P0-3 sync_monitor를 다른 이름으로 읽는다(수정 없음, 읽기 전용)."""
    spec = importlib.util.spec_from_file_location('sync_monitor_orig', ORIG / 'sync_monitor.py')
    m = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = m
    spec.loader.exec_module(m)
    return m


class World:
    """한 감시기를 모형 시계로 구동. theta = Edge 벽시계 - Central 벽시계. adj_visible=False면 조정이 raw에도 반영된다(관측 불가)."""

    def __init__(self, kind, monitor_cls=None, config_cls=SyncConfig, **kw):
        self.t = T0
        self.theta = 3 * MS
        self.e_adj = 0
        self.c_adj = 0
        if kind.startswith('interval'):
            kw.setdefault('central_adj_fn', lambda: self.c_adj)
        cls = monitor_cls or MONITORS[kind]
        self.m = cls(config_cls(robot_id='r', central_session_id='cs', require_auth=False), None, **kw)
        self.k = 0
        self.last_reply = None

    def health(self):
        self.k += 1
        for role, wall, now in (('central', self.t + self.c_adj, self.m.update_central), ('edge', self.t + self.theta, self.m.update_edge_health)):
            now({'role': role, 'robot_id': 'r', 'sender_id': role, 'boot_id': role, 'session_id': role, 'seq': self.k, 'wall_ns': wall,
                 'mono_ns': self.t, 'boottime_ns': self.t, 'chrony_csv': CSV % (wall / 1e9 - 1)}, self.t)

    def probe(self, up_ms=1.0, down_ms=1.0, raw=True, deliver=True):
        req = self.m.issue_probe(self.t, self.t + self.c_adj)
        t1 = self.t
        te = t1 + int(up_ms * MS)
        t4 = te + int(down_ms * MS)
        theta = self.theta
        rep = {'robot_id': 'r', 'central_session_id': 'cs', 'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': 'edge',
               't2_e_wall_ns': te + theta, 't2_e_mono_ns': te, 't3_e_wall_ns': te + theta, 't3_e_mono_ns': te}
        if raw:                                               # raw = 벽시계 - adj(그 호스트가 가한 조정). 보이지 않는 점프는 adj에 없다
            rep.update(t2_e_raw_ns=rep['t2_e_wall_ns'] - self.e_adj, t3_e_raw_ns=rep['t3_e_wall_ns'] - self.e_adj)
        self.t = t4
        self.last_reply = rep
        return self.m.on_probe_reply(rep, t4, t4 + self.c_adj) if deliver else None

    def step_edge(self, ms, visible=True):
        self.theta += int(ms * MS)
        if visible:
            self.e_adj += int(ms * MS)

    def cycle(self, **kw):
        self.t += S // 2
        self.health()
        self.probe(**kw)
        return self.m.evaluate(self.t)



class CommonTest(unittest.TestCase):
    def test_latest_candidate_equals_original_p0_3(self):
        """A는 원본 P0-3와 판정·오프셋·상한이 같아야 한다(리팩터링 회귀)."""
        orig = load_original()
        rng = random.Random(7)
        a, b = World('latest'), World('latest', monitor_cls=orig.SyncMonitor, config_cls=orig.SyncConfig)
        for i in range(400):
            up, down = rng.choice((0.5, 3, 12, 45)), rng.choice((0.5, 3, 12, 45))
            if i == 250:
                a.theta += 6 * MS
                b.theta += 6 * MS
            da, db = a.cycle(up_ms=up, down_ms=down), b.cycle(up_ms=up, down_ms=down)
            self.assertEqual((da.ok, da.reason, da.offset_ns, da.worst_abs_error_ns), (db.ok, db.reason, db.offset_ns, db.worst_abs_error_ns), i)

    def test_limit_unchanged(self):
        self.assertEqual(CLOCK_LIMIT_NS, 20_000_000)
        for k in MONITORS:
            self.assertEqual(World(k).m.cfg.clock_limit_ns, 20_000_000)

    def test_replayed_reply_adds_no_sample(self):
        for k in ('rfc8', 'interval'):
            w = World(k)
            for _ in range(5):
                w.cycle()
            n = len(w.m.samples)
            self.assertEqual(w.m.on_probe_reply(w.last_reply, w.t, w.t), 'PROBE_UNKNOWN_OR_REPLAYED')
            self.assertEqual(len(w.m.samples), n)


class IntervalTest(unittest.TestCase):
    def up(self, kind='interval', n=6, **kw):
        w = World(kind)
        for _ in range(n):
            d = w.cycle(**kw)
        self.assertTrue(d.ok, d.reason)
        return w

    def test_initial_evidence_required(self):
        w = World('interval')
        got = [w.cycle() for _ in range(4)]
        self.assertEqual([d.reason for d in got[:3]], ['CLOCK_EVIDENCE_INSUFFICIENT'] * 3)
        self.assertTrue(got[3].ok)
        self.assertIsNone(w.m.latched_fault)

    def test_one_delayed_probe_does_not_exceed_but_latest_does(self):
        for kind, ok in (('latest', False), ('interval', True)):
            w = World(kind)
            for _ in range(6):
                w.cycle()
            d = w.cycle(up_ms=1, down_ms=45)
            self.assertEqual(d.ok, ok, (kind, d.reason))

    def test_bound_contains_truth_under_asymmetric_jitter_and_drift(self):
        rng = random.Random(3)
        for kind in ('interval', 'interval2'):
            w = World(kind)
            for i in range(1500):
                drift = int(rng.uniform(-0.04, 0.04) * MS)             # 0.5 s당 ±40 µs = ±80 ppm (예산 150 ppm 안)
                w.theta += drift                                       # 하드웨어 drift: adj로 보이지 않음
                d = w.cycle(up_ms=rng.uniform(0.1, 60), down_ms=rng.uniform(0.1, 60))
                self.assertIsNone(w.m.latched_fault, (kind, i, d.reason))
                lo, hi, _ = w.m.last_bounds
                if lo is not None and d.reason in ('OK', 'CLOCK_OFFSET_EXCEEDS_LIMIT'):
                    self.assertLessEqual(lo - 50_000, w.theta, (kind, i))
                    self.assertGreaterEqual(hi + 50_000, w.theta, (kind, i))

    def test_visible_step_is_shifted_into_old_samples(self):
        """9 ms 점프(연속성 임계 10 ms 미만): adj로 보이므로 과거 표본이 함께 이동해 상한이 새 θ를 포함한다."""
        w = World('interval')
        w.theta = 14 * MS
        for _ in range(6):
            self.assertIsNone(w.m.latched_fault)
            d = w.cycle()
        w.step_edge(9)
        d = w.cycle(up_ms=30, down_ms=30)                              # 넓은 새 프로브
        self.assertFalse(d.ok, d.reason)
        self.assertGreater(d.worst_abs_error_ns, CLOCK_LIMIT_NS)

    def test_rfc_filter_masks_the_same_step(self):
        """비교 기록: B는 같은 상황에서 과거의 좁은 표본을 골라 정상으로 판정한다(채택하지 않는 이유)."""
        w = World('rfc8')
        w.theta = 14 * MS
        for _ in range(6):
            w.cycle()
        w.step_edge(9)
        self.assertTrue(w.cycle(up_ms=30, down_ms=30).ok)

    def test_invisible_jump_with_tight_probe_latches_contradiction(self):
        w = self.up()
        w.step_edge(9, visible=False)                  # 10 ms 연속성 검사보다 작아 상태 보고만으로는 잡히지 않는다
        d = w.cycle()
        self.assertEqual(d.reason, 'CLOCK_PROBE_INTERVALS_CONTRADICT')
        self.assertEqual(w.m.latched_fault, 'CLOCK_PROBE_INTERVALS_CONTRADICT')
        self.assertEqual(len(w.m.samples), 0)

    def test_large_invisible_jump_still_caught_by_original_step_check(self):
        for kind in MONITORS:
            w = self.up(kind)
            w.step_edge(15, visible=False)
            self.assertEqual(w.cycle().reason, 'EDGE_WALL_STEP_JUMP', kind)

    def test_known_limit_invisible_jump_hidden_by_wide_probes(self):
        """알려진 한계(가정 위반): 관측 불가능한 점프 + 넓은 새 프로브면 창 안의 과거 표본이 장애를 가린다. 창이 지나면 막힌다."""
        for kind, window in (('interval', 4.0), ('interval2', 2.0)):
            w = World(kind)
            w.theta = 14 * MS
            for _ in range(8):
                w.cycle()
            w.step_edge(9, visible=False)
            masked = 0.0
            for _ in range(12):
                d = w.cycle(up_ms=35, down_ms=35)
                if not d.ok:
                    break
                masked += 0.5
            self.assertGreater(masked, 0.0, kind)
            self.assertLessEqual(masked, window, kind)

    def test_central_adjustment_detected_immediately(self):
        w = self.up()
        w.theta -= 25 * MS
        w.c_adj += 25 * MS                                             # Central 벽시계 +25 ms(새 메시지 없이)
        d = w.m.evaluate(w.t)
        self.assertFalse(d.ok, d.reason)

    def test_latest_probe_unusable_never_falls_back_to_old(self):
        w = self.up()
        d = w.cycle(raw=False)
        self.assertEqual(d.reason, 'CLOCK_NO_FRESH_SAMPLE')
        self.assertFalse(d.ok)

    def test_old_samples_expire_and_stale_probe_blocks(self):
        w = self.up()
        for _ in range(5):                                             # 상태 보고만 계속, 프로브 유실
            w.t += S // 2
            w.health()
        self.assertEqual(w.m.evaluate(w.t).reason, 'CLOCK_PROBE_EXPIRED')

    def test_reset_generation_drops_samples(self):
        w = self.up()
        w.m.reset_generation('cs2')
        self.assertEqual(len(w.m.samples), 0)
        self.assertFalse(w.m.established)

    def test_read_adj(self):
        pair = read_adj()
        self.assertIsNotNone(pair)
        a = pair[0] - pair[1]
        b = read_adj()
        self.assertLess(abs((b[0] - b[1]) - a), ADJ_GUARD_NS)


if __name__ == '__main__':
    unittest.main()
