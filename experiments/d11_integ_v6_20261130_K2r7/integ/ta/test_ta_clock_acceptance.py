"""[T-A 준비] 시계 '증명 실패'와 '동기 이상'을 가르는 수용 시험(합성 시계, ROS 없음). 2026-11-30 사용자 승인 T-A의 합격 기준.

사용: python3 -s -B integ/ta/test_ta_clock_acceptance.py [실험 폴더 루트]
지금(T-A 구현 전) 기대: CurrentBehaviour 는 통과(고장 주입이 실제로 걸린다는 양성 대조), Reprove* 는 실패(기능이 아직 없음).
구현 뒤 기대: 전부 통과. 20 ms 한도·판정식·chrony 기준은 시험에서 바꾸지 않는다.

제안 API(구현 전, 설계 문서 TA_DESIGN_20261130.md §4): ClockGate(reprove_hold_s=None)
  None  = 지금 동작(한 번 정상 뒤의 실패는 모두 영구 래치)
  숫자  = '증명 실패' 사유만 래치하지 않고 닫아 두었다가, 그 시간 동안 연속 정상이면 다시 ok. 그 밖의 사유는 영구 래치.
학습 메모: '증명 실패'는 시계가 틀렸다는 증거가 아니라 맞다고 증명할 증거가 모자란 상태다. 왕복 지연이 길면 오프셋 구간이 넓어져
한도를 넘지만 구간은 0을 포함한다. 구간 전체가 한도 밖이면 실제로 어긋났다는 증거이므로 영구 래치해야 한다.
"""
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and Path(sys.argv[1]).is_dir() else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tests'))
sys.path.insert(0, str(ROOT / 'candidate' / 'edge_link'))
from test_clock_link import ChainBase, clock_link                    # noqa: E402

HOLD_S = 2.0                      # 시험을 짧게 하려는 값. 현장 값은 10 s(제안, E1에서 승인된 '연속 정상 10 s'를 재사용)
LIMIT_NS = 20_000_000


class LateReplies:
    """감시기 앞에 끼우는 대리자: 프로브 응답을 delay_s 만큼 늦게 전달해 왕복 지연(Wi-Fi 지연)을 만든다."""

    def __init__(self, monitor):
        self.m, self.delay_s, self.queue = monitor, 0.0, []

    def due_probe(self):
        return self.m.due_probe()

    def on_edge_health(self, *a):
        return self.m.on_edge_health(*a)

    def on_probe_reply(self, reply, _mono, _wall):
        self.queue.append((time.monotonic() + self.delay_s, reply))

    def flush(self):
        while self.queue and self.queue[0][0] <= time.monotonic():
            _, r = self.queue.pop(0)
            if not self.drop(r):
                self.m.on_probe_reply(r, time.monotonic_ns(), time.time_ns())

    drop = staticmethod(lambda reply: False)          # 시험이 바꿔 끼우는 '이 응답은 잃어버림' 규칙


class Base(ChainBase):
    hold = None

    def start(self):
        super().start()
        if self.hold is not None:
            self.gate = clock_link.ClockGate(reprove_hold_s=self.hold)     # 구현 전에는 여기서 TypeError
        self.late = LateReplies(self.mon)
        self.edge.m = self.late

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.late.flush()
            if super().spin(0.01, until):
                return True
        return False

    def delay(self, s):
        self.late.delay_s = s


class CurrentBehaviour(Base):
    """양성 대조(지금도 통과해야 함): 주입한 지연·편향이 실제로 해당 사유를 만들고, 지금 코드는 그것을 영구 래치한다."""

    def test_delay_makes_straddling_exceed_and_latches(self):
        reason, _ = self.fail_after(lambda: self.delay(0.06), within=5.0)
        self.assertEqual(reason, 'CLOCK_OFFSET_EXCEEDS_LIMIT')
        st = self.gate.status
        self.assertTrue(st['bound_lo_ns'] <= LIMIT_NS and st['bound_hi_ns'] >= -LIMIT_NS, st)   # 한도에 걸친 구간
        self.assert_latched(lambda: self.delay(0.0))


class ReproveProofFailures(Base):
    hold = HOLD_S

    def interrupted_then_back(self, break_it, restore):
        self.up()
        break_it()
        self.assertTrue(self.spin(5.0, lambda: not self.gate.ok), self.gate.reason)
        self.assertIsNone(self.gate.latched)
        self.spin(1.0)
        self.assertEqual((self.gate.ok, self.gate.latched), (False, None))
        restore()
        started = time.monotonic()
        self.assertFalse(self.spin(HOLD_S * 0.7, lambda: self.gate.ok), '연속 정상 시간이 차기 전에 열리면 안 된다')
        self.assertEqual(self.gate.offsets(), (None, None))            # 닫혀 있는 동안 센서 관문에 오프셋을 주지 않는다
        self.assertTrue(self.spin(HOLD_S + 4.0, lambda: self.gate.ok), self.gate.reason)
        self.assertGreaterEqual(time.monotonic() - started, HOLD_S)
        self.assertIsNone(self.gate.latched)

    def test_rtt_spike_blocks_without_latch(self):
        self.interrupted_then_back(lambda: self.delay(0.06), lambda: self.delay(0.0))

    def test_edge_evidence_gap_blocks_without_latch(self):
        self.interrupted_then_back(lambda: setattr(self.edge, 'alive', False), lambda: setattr(self.edge, 'alive', True))

    def test_second_spike_during_hold_restarts_hold(self):
        self.up()
        self.delay(0.06)
        self.assertTrue(self.spin(5.0, lambda: not self.gate.ok))
        self.delay(0.0)
        self.spin(HOLD_S * 0.6)
        self.delay(0.06)
        self.spin(1.2)
        self.delay(0.0)
        self.assertFalse(self.spin(HOLD_S * 0.7, lambda: self.gate.ok), '새 이상 뒤에는 처음부터 다시 센다')
        self.assertIsNone(self.gate.latched)


class ReproveKeepsLatch(Base):
    """동기 이상은 T-A를 켜도 영구 래치(기존 정책 유지)."""
    hold = HOLD_S

    def anomaly(self, side, patch, within=4.5):
        ctl = self.edge_ctl if side == 'edge' else self.central_ctl
        self.fail_after(lambda: self.write(ctl, patch), within=within)
        self.assert_latched(lambda: self.write(ctl, {}))

    def test_edge_wall_step(self):
        self.anomaly('edge', {'wall_bias_ns': 30_000_000})

    def test_edge_unsynchronised(self):
        self.anomaly('edge', {'leap': 'Not synchronised'})

    def test_central_ref_stale(self):
        self.anomaly('central', {'ref_age_s': 301.0})

    def test_central_source_change(self):
        self.anomaly('central', {'ref_id': 'C0A80001'})

    def test_central_chronyd_unresponsive(self):
        self.anomaly('central', {'unresponsive': True})

    def test_edge_chronyd_unresponsive(self):
        """LIMO chrony가 멈추면 상태 보고만 끊기고 프로브는 온다. 통신 공백과 달리 2 s 넘게 이어지면 영구 래치."""
        self.fail_after(lambda: self.write(self.edge_ctl, {'unresponsive': True}), within=5.0)
        self.spin(3.0)
        self.assert_latched(lambda: self.write(self.edge_ctl, {}))

    def test_monitor_hang(self):
        self.up()
        open(self.hang, 'w').close()
        self.assertTrue(self.spin(4.0, lambda: self.gate.latched is not None), self.gate.reason)

    def test_offset_wholly_outside_limit_latches(self):
        """step 판정(10 ms)을 피해 8 ms씩 밀어 구간 전체가 한도 밖이 되게 한다 → 증명 실패가 아니라 실제 어긋남."""
        self.up()
        for k in range(1, 6):
            self.write(self.edge_ctl, {'wall_bias_ns': k * 8_000_000})
            self.spin(1.4)
        self.assertIsNotNone(self.gate.latched, self.gate.reason)
        st = self.mon.latest()                 # 양성 대조: 주입이 실제로 '구간 전체가 한도 밖'을 만들었는가
        self.assertTrue(st['bound_lo_ns'] > LIMIT_NS or st['bound_hi_ns'] < -LIMIT_NS, st)
        self.write(self.edge_ctl, {})
        self.spin(HOLD_S + 2.0)
        self.assertFalse(self.gate.ok)

    def test_chrony_bound_exceed_latches(self):
        """프로브는 정상인데 chrony 상한(B)이 한도를 넘음 → 동기화 이상이므로 래치."""
        self.anomaly('edge', {'root_delay_s': 0.06})

    def test_anomaly_during_interruption_latches(self):
        self.up()
        self.delay(0.06)
        self.assertTrue(self.spin(5.0, lambda: not self.gate.ok))
        self.write(self.central_ctl, {'ref_id': 'C0A80001'})
        self.assertTrue(self.spin(4.0, lambda: self.gate.latched is not None), self.gate.reason)
        self.write(self.central_ctl, {})
        self.delay(0.0)
        self.spin(HOLD_S + 2.0)
        self.assertFalse(self.gate.ok)


class ReproveAnomalyHiddenByExpiry(Base):
    """[독립 검토 ⑤·⑦, Claude-06] 프로브·보고가 만료된 동안 생겼다 사라진 동기 이상은 영구 래치여야 한다."""
    hold = HOLD_S

    def hidden(self, side, patch, expect):
        self.up()
        self.late.drop = lambda r: True                              # 프로브 응답 유실 → CLOCK_PROBE_EXPIRED
        self.assertTrue(self.spin(5.0, lambda: not self.gate.ok), self.gate.reason)
        self.assertIsNone(self.gate.latched)
        ctl = self.edge_ctl if side == 'edge' else self.central_ctl
        self.write(ctl, patch)
        self.spin(2.0)
        self.write(ctl, {})                                          # 이상이 사라진 뒤에 프로브가 돌아온다
        self.spin(1.2)
        self.late.drop = lambda r: False
        self.spin(HOLD_S + 3.0)
        self.assertFalse(self.gate.ok, self.gate.reason)
        self.assertIsNotNone(self.gate.latched)
        self.assertIn(expect, self.gate.latched)

    def test_edge_unsynchronised_during_probe_gap(self):
        self.hidden('edge', {'leap': 'Not synchronised'}, 'EDGE_CLOCK_UNSYNCED')

    def test_central_unsynchronised_during_probe_gap(self):
        self.hidden('central', {'leap': 'Not synchronised'}, 'CENTRAL_CLOCK_UNSYNCED')

    def test_central_ref_stale_during_probe_gap(self):
        self.hidden('central', {'ref_age_s': 301.0}, 'CENTRAL_REF_TIME_STALE')

    def test_edge_chrony_bound_during_probe_gap(self):
        self.hidden('edge', {'root_delay_s': 0.06}, 'CHRONY_BOUND_EXCEEDS_LIMIT')

    def test_probe_gap_without_anomaly_still_reopens(self):
        self.up()
        self.late.drop = lambda r: True
        self.assertTrue(self.spin(5.0, lambda: not self.gate.ok))
        self.spin(1.0)
        self.late.drop = lambda r: False
        self.assertTrue(self.spin(HOLD_S + 4.0, lambda: self.gate.ok), self.gate.reason)
        self.assertIsNone(self.gate.latched)

    def test_health_outage_with_intermittent_probe_loss_latches(self):
        """프로브가 간헐적으로 끊겨도 'Edge 보고만 없음'은 누적해서 2 s면 래치."""
        self.up()
        began = time.monotonic()
        self.late.drop = lambda r: ((time.monotonic() - began) % 2.5) > 1.3     # 2.5 s마다 약 1.2 s 응답 유실
        self.write(self.edge_ctl, {'unresponsive': True})
        self.assertTrue(self.spin(14.0, lambda: self.gate.latched is not None), self.gate.reason)
        self.assertEqual(self.gate.latched, 'EDGE_HEALTH_LOST_WITH_LIVE_PROBE')


class SampleAnomalyCounter(unittest.TestCase):
    def test_burst_between_evaluations_is_counted(self):
        """평가 사이에 이상 표본과 정상 표본이 몰려 와도 누적값이 남는다."""
        import secrets
        from sync_monitor import SyncMonitor, SyncConfig
        key = secrets.token_bytes(32)
        m = SyncMonitor(SyncConfig(), key)
        src = clock_link.ChronySource.__new__(clock_link.ChronySource)
        import json as j, tempfile, os
        d = tempfile.mkdtemp()
        ctl = os.path.join(d, 'c.json')
        for seq, patch in ((1, {}), (2, {'leap': 'Not synchronised'}), (3, {})):
            with open(ctl, 'w') as f:
                j.dump(patch, f)
            line, bias = clock_link.ChronySource('synthetic:' + ctl, True).sample()
            msg = j.loads(clock_link.health_message('edge', 'limo-01', 'boot-e', 'sess', seq, line, bias, key))
            m.update_edge_health(msg, time.monotonic_ns())
        self.assertEqual((m.anomaly_count, m.last_anomaly), (1, 'EDGE_CLOCK_UNSYNCED'))
        self.assertIsNone(m.sample_anomaly())


class CurrentAnomalyInjection(ReproveKeepsLatch):
    """양성 대조(지금도 통과해야 함): 위 이상 주입들이 지금 코드에서 실제로 래치를 만든다."""
    hold = None


class ReproveRules(unittest.TestCase):
    """분류와 실행 인자 규칙(합성 상태, 시간 흐름 없음)."""

    def status(self, **kw):
        base = {'reason': 'CLOCK_OFFSET_EXCEEDS_LIMIT', 'latched_fault': None, 'bound_lo_ns': -50_000_000, 'bound_hi_ns': 1_000_000,
                'chrony_worst_ns': 1_000_000}
        return {**base, **kw}

    def test_classification(self):
        from clock_reprove import proof_failure
        self.assertTrue(proof_failure(self.status()))
        self.assertTrue(proof_failure({'reason': 'CLOCK_PROBE_EXPIRED'}))
        for bad in (self.status(chrony_worst_ns=21_000_000), self.status(bound_lo_ns=21_000_000, bound_hi_ns=60_000_000),
                    self.status(bound_lo_ns=-60_000_000, bound_hi_ns=-21_000_000), self.status(bound_lo_ns=-1, bound_hi_ns=1),
                    self.status(chrony_worst_ns=None), self.status(bound_lo_ns=None), self.status(latched_fault='EDGE_WALL_STEP_JUMP')):
            self.assertFalse(proof_failure(bad), bad)
        for reason in ('CENTRAL_REF_TIME_STALE', 'EDGE_REF_TIME_STALE', 'CENTRAL_CHRONYD_UNRESPONSIVE', 'EDGE_CLOCK_UNSYNCED',
                       'CENTRAL_HEALTH_EXPIRED', 'EDGE_UNEXPECTED_REF_SOURCE', 'SYNC_MONITOR_EXPIRED', 'SOMETHING_NEW', None):
            self.assertFalse(proof_failure({'reason': reason}), reason)

    def test_hold_argument_rules(self):
        import clock_reprove as r
        self.assertIsNone(r.hold_problem(0.0, True))
        self.assertIsNone(r.hold_problem(10.0, True))
        self.assertIsNone(r.hold_problem(2.0, False))
        for hold in (-1.0, float('nan'), float('inf'), 9.9):
            self.assertIsNotNone(r.hold_problem(hold, True), hold)
        self.assertEqual((r.PROBE_PERIOD_S, r.APPROVED_HOLD_S), (clock_link.HEALTH_PERIOD_S, 10.0))

    def test_default_gate_is_previous_watchdog(self):
        from sync_monitor import IndependentSyncWatchdog
        self.assertIs(type(clock_link.ClockGate().watchdog), IndependentSyncWatchdog)
        self.assertEqual((clock_link.ClockGate().reproving, clock_link.ClockGate().cuts), (None, 0))

    def test_sensor_epoch_after_reproof(self):
        """다시 증명된 뒤 새 세대: 그 전에 찍힌 표본은 PRE_EPOCH, 시계와 무관한 차단은 남고, 다음 하트비트 전에는 연결이 아니다."""
        from d2_staging_guard import Config, StagingGuard
        g = StagingGuard(Config(backlog_hold_s=0.0))
        g.clock_offset_ns, g.clock_uncertainty_ns = 1_000_000, 2_000_000
        t0 = 1_000_000_000_000
        self.assertFalse(g.clock_epoch(0.0, t0))                      # 아직 Edge boot를 모름
        g.on_heartbeat(0.0, t0, 7, 3)
        self.assertIsNone(g.accept('scan', 0.1, t0 + 100_000_000))
        epoch = g.epoch
        self.assertTrue(g.clock_epoch(12.0, t0 + 12_000_000_000))
        self.assertEqual((g.epoch, g.connected), (epoch + 1, False))
        self.assertIsNotNone(g.accept('scan', 12.0, t0 + 12_100_000_000))
        g.on_heartbeat(12.1, t0 + 12_100_000_000, 7, 3)
        self.assertEqual(g.accept('scan', 12.2, t0 + 11_900_000_000), 'PRE_EPOCH')     # 닫혀 있던 동안 찍힌 지연 표본
        self.assertEqual(g.accept('scan', 12.2, t0 + 12_010_000_000), 'PRE_EPOCH')     # 여유(20 ms) 안
        self.assertIsNone(g.accept('scan', 12.3, t0 + 12_200_000_000))
        g.block = 'CAMERA_INFO_CHANGED'
        g.clock_epoch(30.0, t0 + 30_000_000_000)
        self.assertEqual(g.block, 'CAMERA_INFO_CHANGED')


del ChainBase, Base

if __name__ == '__main__':
    unittest.main(verbosity=2)
