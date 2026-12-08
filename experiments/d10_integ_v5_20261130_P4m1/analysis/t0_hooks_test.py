"""T0 오프라인 단위: 5A가 central_net·보고기에 더한 계측 코드를 **ROS 통신 없이** 실행한다(노드 생성 없음, 가짜 self).
확인: (1) 계측이 켜져도 감시기에 전달되는 데이터·발행 본문이 같고 (2) 기록 필드가 뜻대로이며 (3) 끄면 기록이 없다.
특성 시험(CharacterizationTest)은 **현재 코드(4C 없음)의 동작**을 드러낸다. 통과가 '안전하다'는 뜻이 아니다.
실행: ROS·분산 패키지 환경을 source한 뒤 python3 -s -B analysis/t0_hooks_test.py (시험 전용 임시 폴더는 T0_TMP, 지우지 않는다)."""
import contextlib
import io
import json
import os
import secrets
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link'):
    sys.path.insert(0, str(ROOT / p))
os.environ['D5_CLOCK_TRACE'] = '1'                       # 보고기는 import 때 읽는다

import central_net                                        # noqa: E402
import clock_link                                         # noqa: E402
import edge_clock_reporter as rep                         # noqa: E402
from rclpy.qos_event import UnsupportedEventTypeError      # noqa: E402
from std_msgs.msg import String                           # noqa: E402
from sync_monitor import verify_clock_health_hmac          # noqa: E402

CN = central_net.CentralNet


class Base(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix='t0hooks-', dir=os.environ['T0_TMP'])
        self.ctl = self.dir + '/clock.json'
        Path(self.ctl).write_text('{}')
        self.key = secrets.token_bytes(32)
        self.source = clock_link.ChronySource('synthetic:' + self.ctl, True)
        self.mon = clock_link.ClockMonitorThread('limo-01', self.key, clock_link.ChronySource('synthetic:' + self.ctl, True))
        self.line = self.source.sample()[0]
        self.mon._central_sample(self.line, 0)
        self.seq = {}

    def tearDown(self):
        self.mon.close()

    def health(self, session, bias=0):
        self.seq[session] = self.seq.get(session, 0) + 1
        return clock_link.health_message('edge', 'limo-01', 'boot-e', session, self.seq[session], self.source.sample()[0], bias, self.key)

    def reply(self, probe, bias=0):
        t2 = time.monotonic_ns()
        return clock_link.probe_reply(probe, 'limo-01', 'boot-e', bias, self.key, t2, time.time_ns()), t2

    def probe(self):
        self.mon._next_probe = 0.0
        return self.mon.due_probe()

    def fake_central(self, trace=True):
        f = types.SimpleNamespace(trace_on=trace, trace_sessions=set(), trace_probe_seqs=set(), trace_graph={},
                                  trace_probe_status=None, trace_tick_mono=None, clock=self.mon, events=[])
        f.event = lambda kind, **d: f.events.append(dict(event=kind, **d))
        f.trace_field = CN.trace_field
        return f

    def of(self, f, kind):
        return [e for e in f.events if e['event'] == kind]


class CentralHooksTest(Base):
    def test_health_record_fields_and_data_unchanged(self):
        f = self.fake_central()
        first = self.health('aaaaaaaaaaaa')
        CN.on_clock_health(f, first)
        self.assertEqual(self.mon.monitor.edge_sample.seq, 1)
        CN.on_clock_health(f, first)                      # 같은 순번 재전송 → 감시기가 채택하지 않음
        rx = self.of(f, 'trace_health_rx')
        self.assertEqual([(e['session'], e['seq'], e['taken']) for e in rx], [('aaaaaaaa', 1, True), ('aaaaaaaa', 1, True)])
        self.assertGreaterEqual(rx[0]['handler_ms'], 0)
        self.assertEqual(len(self.of(f, 'trace_health_first')), 1)

    def test_taken_flag_means_current_sample_not_this_delivery(self):
        """관측 한계: 'taken'은 감시기의 현재 표본이 그 세션·순번인지다. 중복 수신도 참이 된다."""
        f = self.fake_central()
        m = self.health('aaaaaaaaaaaa')
        CN.on_clock_health(f, m)
        CN.on_clock_health(f, m)
        self.assertIn('EDGE_STALE_SEQ', self.mon.rejects())
        self.assertTrue(self.of(f, 'trace_health_rx')[1]['taken'])

    def test_second_session_latch_recorded(self):
        f = self.fake_central()
        CN.on_clock_health(f, self.health('aaaaaaaaaaaa'))
        CN.on_clock_health(f, self.health('bbbbbbbbbbbb'))
        latch = self.of(f, 'trace_monitor_latch')
        self.assertEqual([(e['reason'], e['via']) for e in latch], [('EDGE_SESSION_CHANGED', 'health')])

    def test_trace_off_records_nothing_same_state(self):
        f = self.fake_central(trace=False)
        CN.on_clock_health(f, self.health('aaaaaaaaaaaa'))
        r, _ = self.reply(self.probe())
        CN.on_clock_probe(f, r)
        self.assertEqual(f.events, [])
        self.assertIsNotNone(self.mon.monitor.last_probe)

    def test_probe_record_accept_and_second_reply(self):
        f = self.fake_central()
        CN.on_clock_health(f, self.health('aaaaaaaaaaaa'))
        p = self.probe()
        r1, t1 = self.reply(p)
        r2, t2 = self.reply(p)
        CN.on_clock_probe(f, r1)
        CN.on_clock_probe(f, r2)
        rx = self.of(f, 'trace_probe_rx')
        self.assertEqual([(e['t2_mono_ns'], e['accepted']) for e in rx], [(t1, True), (t2, False)])
        self.assertEqual(rx[1]['reject'], ['PROBE_UNKNOWN_OR_REPLAYED'])
        self.assertEqual(len(self.of(f, 'trace_probe_second_reply')), 1)

    def test_tick_records_probe_tx_used_graph_and_gap(self):
        f = self.fake_central()
        published = []
        f.sensor_block, f.guard = None, types.SimpleNamespace()
        f.clock_gate = clock_link.ClockGate()
        f.probe_pub = types.SimpleNamespace(publish=lambda m: published.append(m.data))
        f.count_publishers = lambda topic: 1
        f.revoke_local = lambda why: None
        f.binder = types.SimpleNamespace(snapshot=lambda now: {})
        CN.on_clock_health(f, self.health('aaaaaaaaaaaa'))
        self.mon.start()
        CN.clock_tick(f)
        self.assertTrue(published)
        r, _ = self.reply(published[-1])
        CN.on_clock_probe(f, r)
        end = time.monotonic() + 1.0
        while time.monotonic() < end and not any(e.get('ok') for e in self.of(f, 'trace_probe_used')):
            CN.on_clock_health(f, self.health('aaaaaaaaaaaa'))
            time.sleep(0.05)
            CN.clock_tick(f)
        sent = [e['seq'] for e in self.of(f, 'trace_probe_tx')]
        used = [e for e in self.of(f, 'trace_probe_used') if e.get('ok')]
        self.assertTrue(sent and used)
        self.assertEqual(used[0]['seq'], sent[0])
        self.assertIsNotNone(used[0]['bound_lo_ns'])
        self.assertEqual(sorted(e['topic'] for e in self.of(f, 'trace_graph')), ['/edge/clock_health', '/edge/clock_probe_resp'])
        self.assertTrue(self.of(f, 'trace_tick_gap'))      # 50 ms 간격으로 불렀으므로 30 ms 초과가 기록돼야 한다

    def test_subscription_lost_event_supported_and_fallback(self):
        for unsupported in (False, True):
            f = self.fake_central()
            calls = []

            def create(typ, topic, cb, qos, event_callbacks=None, unsupported=unsupported):
                calls.append(event_callbacks is not None)
                if unsupported and event_callbacks is not None:
                    raise UnsupportedEventTypeError('test')
                return 'sub'
            f.create_subscription = create
            self.assertEqual(CN.clock_subscription(f, '/edge/clock_health', lambda m: None, 5), 'sub')
            self.assertEqual(calls, [True, False] if unsupported else [True])
            self.assertEqual(self.of(f, 'trace_lost_event')[0]['supported'], not unsupported)


class ReporterHooksTest(Base):
    def fake_reporter(self):
        f = types.SimpleNamespace(traced=set(), match_counts={}, session_id='cccccccccccccccc', seq=0, robot_id='limo-01',
                                  boot_id='boot-e', key=self.key, declared={}, lock=threading.Lock(), bias_ns=0,
                                  source=types.SimpleNamespace(raw_bias_ns=0), subs=0, out=[], resp=[])
        f.health_pub = types.SimpleNamespace(get_subscription_count=lambda: f.subs, publish=lambda m: f.out.append(m.data))
        f.resp_pub = types.SimpleNamespace(get_subscription_count=lambda: f.subs, publish=lambda m: f.resp.append(m.data))
        f.trace_match = lambda: rep.Reporter.trace_match(f)
        return f

    def run_flush(self, f):
        buf = io.StringIO()
        f.pending = (self.source.sample()[0], 0, time.monotonic())
        with contextlib.redirect_stdout(buf):
            rep.Reporter.flush(f)
        return [json.loads(x[len('edge_clock: TRACE '):]) for x in buf.getvalue().splitlines() if x.startswith('edge_clock: TRACE ')]

    def test_publish_records_before_and_after_match(self):
        f = self.fake_reporter()
        a = [t for t in self.run_flush(f) if t['stage'] == 'health_publish']
        f.subs = 1
        lines = self.run_flush(f)
        b = [t for t in lines if t['stage'] == 'health_publish']
        self.assertEqual([(x['seq'], x['matched']) for x in a + b], [(1, 0), (2, 1)])
        self.assertIn('matched_health', [t['stage'] for t in lines])
        body = json.loads(f.out[-1])
        self.assertEqual((body['seq'], body['session_id']), (2, 'cccccccccccccccc'))
        self.assertTrue(verify_clock_health_hmac(body, self.key))

    def test_probe_reply_trace_t2_equals_body(self):
        f = self.fake_reporter()
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rep.Reporter.on_probe(f, String(data=self.probe()))
        line = json.loads(buf.getvalue().split('TRACE ', 1)[1])
        body = json.loads(f.resp[0])
        self.assertEqual(line['t2_mono_ns'], body['t2_e_mono_ns'])
        self.assertEqual(line['probe_seq'], body['seq'])
        self.assertNotIn('session_id', body)               # 5A는 응답 본문을 바꾸지 않는다

    def test_trace_off_publishes_without_output(self):
        f = self.fake_reporter()
        old, rep.TRACE = rep.TRACE, False
        try:
            self.assertEqual(self.run_flush(f), [])
            self.assertEqual(len(f.out), 1)
        finally:
            rep.TRACE = old


class CharacterizationTest(Base):
    """현재 코드(세션 결속 없음)의 동작. 4C를 적용하면 이 시험은 실패해야 정상이다."""

    def mid(self):
        st = self.mon.monitor.emit_status_heartbeat(time.monotonic_ns())
        lo, hi, _ = self.mon.monitor.last_bounds
        return st['ok'], (lo + hi) / 2e6

    def test_other_responder_probe_is_accepted_and_moves_the_estimate(self):
        self.mon.on_edge_health(self.health('aaaaaaaaaaaa'))
        r, _ = self.reply(self.probe())
        self.mon.on_probe_reply(r)
        ok_a, mid_a = self.mid()
        p = self.probe()
        other, t_other = self.reply(p, bias=5_000_000)     # 상태를 한 번도 보내지 않은 응답자, 벽시각 +5 ms
        mine, _ = self.reply(p)
        self.mon.on_probe_reply(other)
        self.mon.on_probe_reply(mine)                      # 늦게 온 정상 응답은 '이미 쓴 요청'으로 거부
        self.assertEqual(self.mon.monitor.last_probe.t2_e_mono_ns, t_other)
        self.assertIsNone(self.mon.monitor.latched_fault)
        self.assertIn('PROBE_UNKNOWN_OR_REPLAYED', self.mon.rejects())
        ok_b, mid_b = self.mid()
        print('\n  characterization: estimate_mid_ms legit=%.3f other=%.3f diff=%.3f ok=%s/%s' % (mid_a, mid_b, mid_b - mid_a, ok_a, ok_b))
        self.assertTrue(ok_a and ok_b)
        self.assertGreater(abs(mid_b - mid_a), 4.0)
        self.assertLess(abs(mid_b - mid_a), 6.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
