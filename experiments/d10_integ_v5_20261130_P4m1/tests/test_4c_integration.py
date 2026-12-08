"""4C 결합 시험: **실제** 해석기·결속 모듈(clock_ingest_wire, clock_binding) + 실제 연결부·감시기. ROS 통신 없음.

필수 회귀 B13·B14a·B14b와 양성 B16(인계 v3 §8), 요청 순번·nonce·Central 세션 확인의 유지, 흐름·수신부 장애의 래치.
두 모듈이 없으면 전부 **건너뜀**이며 통과로 세지 않는다.
공통 불변 조건: 공격 응답 전후로 monitor.last_probe가 같은 객체이고 상태의 probe_seq·offset_ns가 같으며 +5 ms가 반영되지 않는다.
이 파일은 f6의 특성 시험(analysis/t0_hooks_test.py::CharacterizationTest: 다른 응답자를 수락)을 거부 확인으로 대신한다.
"""
import importlib.util
import json
import socket
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link'):
    sys.path.insert(0, str(ROOT / p))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import clock_channel                                            # noqa: E402
import clock_link                                               # noqa: E402
from clock_frames import heartbeat_payload, pack                # noqa: E402
from sync_monitor import sign_clock_health                      # noqa: E402

MISSING = [m for m in ('clock_binding', 'clock_ingest_wire') if importlib.util.find_spec(m) is None]
PREFIX_A, PREFIX_B = bytes(range(1, 13)), bytes(range(101, 113))


def gid(prefix, entity):
    return prefix + bytes([0, 0, entity, 3]) + bytes(8)


HEALTH, PROBE, OTHER_WRITER, STRANGER = gid(PREFIX_A, 4), gid(PREFIX_A, 5), gid(PREFIX_A, 7), gid(PREFIX_B, 5)


@unittest.skipIf(MISSING, '미실행: 모듈 없음 %s' % MISSING)
class BindingRegressionTest(unittest.TestCase):
    def setUp(self):
        import tempfile
        import clock_binding
        import clock_ingest_wire
        ctl = tempfile.mkdtemp(prefix='t4c-int-') + '/clock.json'
        Path(ctl).write_text('{}')
        import secrets
        self.key = secrets.token_bytes(32)
        self.source = clock_link.ChronySource('synthetic:' + ctl, True)
        self.mon = clock_link.ClockMonitorThread('limo-01', self.key, clock_link.ChronySource('synthetic:' + ctl, True))
        self.mon._central_sample(self.source.sample()[0], 0)
        a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        b.setblocking(False)
        self.tx, self.rx = a, b
        self.faults, self.frame_seq, self.seq = [], 0, 0
        self.session = secrets.token_hex(8)
        binding = clock_binding.ClockBinding(self.key, 'limo-01', **clock_channel.CANDIDATE_LIMITS)
        self.binding, self.events = binding, []
        self.ch = clock_channel.ClockChannel(b, clock_ingest_wire.FrameDecoder(), binding, self.mon, clock_ingest_wire.FrameError,
                                             clock_ingest_wire.decode_heartbeat, lambda kind, **d: self.events.append((kind, d)),
                                             lambda why, discard: self.faults.append((why, discard)))

    def tearDown(self):
        self.mon.close()
        self.tx.close()
        self.rx.close()

    def send(self, kind, payload, writer=bytes(24)):
        self.frame_seq += 1
        self.tx.sendall(pack(kind, self.frame_seq, time.monotonic_ns(), payload, writer, rx_wall=time.time_ns()))
        self.ch.poll()

    def beat(self, probe_writers):
        now = time.monotonic_ns()
        self.send(3, heartbeat_payload(now, [HEALTH.hex()], [g.hex() for g in probe_writers]))

    def health(self):
        self.seq += 1
        line = self.source.sample()[0]
        self.send(1, clock_link.health_message('edge', 'limo-01', 'boot-e', self.session, self.seq, line, 0, self.key).encode(), HEALTH)

    def reply(self, writer, session=None, bias=0):
        self.mon._next_probe = 0.0
        probe = self.mon.due_probe()
        text = clock_link.probe_reply(probe, 'limo-01', 'boot-e', bias, self.key, time.monotonic_ns(), time.time_ns(),
                                      session_id=session or self.session)
        self.send(2, text.encode(), writer)

    def estimate(self):
        st = self.mon.monitor.emit_status_heartbeat(time.monotonic_ns())
        lo, hi, _ = self.mon.monitor.last_bounds
        return st, (lo + hi) / 2e6

    def bind_health(self, probe_writers):
        self.beat(probe_writers)
        self.health()
        self.assertEqual((self.faults, self.mon.monitor.edge_sample.seq), ([], 1))

    def attack_is_rejected(self, writer, session):
        before = self.mon.monitor.last_probe
        _, mid = self.estimate()
        self.reply(writer, session=session, bias=5_000_000)
        self.assertEqual(self.faults, [('EDGE_SESSION_CHANGED', False)])
        self.assertIs(self.mon.monitor.last_probe, before)
        self.assertEqual(self.mon.monitor.last_probe.seq, before.seq)
        _, after = self.estimate()
        self.assertLess(abs(after - mid), 0.5)

    def test_b16_same_participant_first_reply_binds(self):
        self.bind_health([PROBE])
        self.reply(PROBE)
        first = self.mon.monitor.last_probe
        self.assertIsNotNone(first)
        self.beat([PROBE])
        self.reply(PROBE)
        self.assertGreater(self.mon.monitor.last_probe.seq, first.seq)
        self.assertEqual(self.faults, [])

    def test_b13_responder_that_never_sent_health(self):
        self.bind_health([PROBE])
        self.reply(PROBE)
        self.beat([PROBE])
        self.attack_is_rejected(STRANGER, 'f' * 16)

    def test_b14a_other_participant_copying_session(self):
        self.bind_health([PROBE])
        self.reply(PROBE)
        self.beat([PROBE])
        self.attack_is_rejected(STRANGER, self.session)

    def test_b14b_other_writer_of_same_participant_after_pin(self):
        self.bind_health([PROBE])
        self.reply(PROBE)
        self.beat([PROBE])
        self.attack_is_rejected(OTHER_WRITER, self.session)

    # ---- 감시기의 요청 순번·nonce 검사와 Central 세션 확인이 그대로인가 ----
    def request(self):
        self.mon._next_probe = 0.0
        return self.mon.due_probe()

    def answer(self, probe, **changes):
        text = clock_link.probe_reply(probe, 'limo-01', 'boot-e', 0, self.key, time.monotonic_ns(), time.time_ns(),
                                      session_id=self.session)
        if not changes:
            return text
        body = {k: v for k, v in json.loads(text).items() if k != 'hmac_hex'}
        return json.dumps(sign_clock_health({**body, **changes}, self.key))

    def deliver(self, text, writer=PROBE):
        self.send(2, text.encode(), writer)

    def test_replay_nonce_and_unknown_seq_do_not_pin_or_move(self):
        self.bind_health([PROBE])
        probe = self.request()
        good = json.loads(self.answer(probe))
        self.deliver(self.answer(probe, probe_nonce=good['probe_nonce'] ^ 1))       # nonce 불일치
        self.deliver(self.answer(probe, seq=good['seq'] + 1000))                    # 모르는 순번
        self.assertIsNone(self.mon.monitor.last_probe)
        self.assertIsNone(self.binding._probe_gid)                                  # 거부된 응답이 writer를 고정하지 않는다(B17)
        text = self.answer(probe)
        self.deliver(text)
        first = self.mon.monitor.last_probe
        self.assertEqual((first.seq, self.binding._probe_gid), (good['seq'], PROBE))
        self.deliver(text)                                                          # 재전송
        self.assertIs(self.mon.monitor.last_probe, first)
        for why in ('PROBE_NONCE_MISMATCH', 'PROBE_UNKNOWN_OR_REPLAYED'):
            self.assertIn(why, self.mon.rejects())
        self.assertEqual(self.faults, [])

    def test_other_central_session_and_bad_signature_do_not_latch(self):
        self.bind_health([PROBE])
        probe = self.request()
        self.deliver(self.answer(probe, central_session_id='0' * 16), STRANGER)     # 다른 Central 실행의 응답
        tampered = json.loads(self.answer(probe))
        tampered['session_id'] = 'f' * 16                                           # 서명 뒤 세션 변조
        self.deliver(json.dumps(tampered), STRANGER)
        self.assertEqual((self.faults, self.mon.monitor.last_probe), ([], None))
        for why in ('PROBE_SESSION_MISMATCH', 'PROBE_AUTH_FAILED'):
            self.assertIn(why, self.mon.rejects())
        self.deliver(self.answer(probe))
        self.assertIsNotNone(self.mon.monitor.last_probe)

    def test_signed_reply_without_session_latches(self):
        self.bind_health([PROBE])
        body = {k: v for k, v in json.loads(self.answer(self.request())).items() if k not in ('hmac_hex', 'session_id')}
        self.deliver(json.dumps(sign_clock_health(body, self.key)))
        self.assertEqual(self.faults, [('EDGE_SESSION_CHANGED', False)])

    def test_clock_reaches_ok_then_path_fault_discards(self):
        self.bind_health([PROBE])
        self.reply(PROBE)
        self.assertTrue(self.mon.monitor.evaluate(time.monotonic_ns()).ok)
        self.tx.close()
        self.ch.poll()
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:EOF', True)])
        self.assertEqual(self.binding.latched, 'EDGE_EVIDENCE_PATH_FAILED:EOF')

    # ---- 프레임·흐름 위반(실제 해석기·결속) ----
    def raw(self, data, reason):
        self.tx.sendall(data)
        self.ch.poll()
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:' + reason, True)])
        self.assertEqual(self.ch.latched, 'EDGE_EVIDENCE_PATH_FAILED:' + reason)

    def beat_bytes(self, **kw):
        now = time.monotonic_ns()
        args = dict(seq=self.frame_seq + 1, rx_mono=now, payload=heartbeat_payload(now, [HEALTH.hex()], [PROBE.hex()]))
        args.update(kw)
        extra = {k: v for k, v in args.items() if k not in ('seq', 'rx_mono', 'payload')}
        return pack(extra.pop('kind', 3), args['seq'], args['rx_mono'], args['payload'], rx_wall=time.time_ns(), **extra)


@unittest.skipIf(MISSING, '미실행: 모듈 없음 %s' % MISSING)
class IpcDelayTest(BindingRegressionTest):
    """IPC 전달 지연: 수신부가 찍은 rx_mono가 그대로 감시기에 가고, 낡음·생존 한도 1.0 s는 지연을 포함해 적용된다."""

    def delayed(self, delay_s):
        """수신부에서 같은 때 받은 생존·상태를 delay_s 늦게 전달한다."""
        stamp, wall = time.monotonic_ns(), time.time_ns()
        text = clock_link.health_message('edge', 'limo-01', 'boot-e', self.session, 1, self.source.sample()[0], 0, self.key)
        beat = heartbeat_payload(stamp, [HEALTH.hex()], [PROBE.hex()])
        time.sleep(delay_s)
        self.tx.sendall(pack(3, 1, stamp, beat, rx_wall=wall) + pack(1, 2, stamp, text.encode(), HEALTH, rx_wall=wall))
        self.ch.poll()
        return stamp

    def test_delay_within_limit_keeps_receive_time(self):
        stamp = self.delayed(0.15)
        self.assertEqual(self.faults, [])
        self.assertEqual(self.mon.monitor.edge_sample.rx_mono_ns, stamp)
        time.sleep(0.9)                                             # 수신부 시각에서 1.0 s를 넘기면(새 생존 없음) 닫힌다
        self.ch.poll()
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:HEARTBEAT_TIMEOUT', True)])

    def test_delay_beyond_graph_freshness_discards_without_latch(self):
        self.delayed(0.45)                                          # 그래프 신선도 300 ms 초과: 버리고 래치하지 않는다
        self.assertEqual(self.faults, [])
        self.assertIsNone(self.mon.monitor.edge_sample)
        self.assertIn('EDGE_EVIDENCE_PATH_FAILED:GRAPH_STALE', self.mon.rejects())

    def test_delay_beyond_limit_is_refused(self):
        self.delayed(1.05)
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:STALE_FRAME', True)])
        self.assertIsNone(self.mon.monitor.edge_sample)

    def test_queue_overflow_error_frame_from_ingest(self):
        self.beat([PROBE])
        self.health()
        self.send(4, b'QUEUE_OVERFLOW dropped=3')
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:INGEST_ERROR', True)])
        self.assertIn('QUEUE_OVERFLOW', [d.get('detail', '') for k, d in self.events if k == 'clock_channel_fault'][0])
        self.mon.fail_path(*self.faults[0])                         # central_net이 하는 일: 폐기 표시가 있으면 앞선 증거도 버린다
        self.assertIsNone(self.mon.monitor.edge_sample)

    def test_partial_frame_then_eof_after_saturation(self):
        self.beat([PROBE])
        self.tx.sendall(pack(4, 2, time.monotonic_ns(), b'QUEUE_OVERFLOW dropped=1')[:30])
        self.tx.shutdown(socket.SHUT_WR)
        self.ch.poll()
        self.assertEqual(self.faults, [('EDGE_EVIDENCE_PATH_FAILED:EOF', True)])


# 상속한 회귀 시험은 BindingRegressionTest에서 한 번만 돌린다.
for _name in [n for n in dir(BindingRegressionTest) if n.startswith('test_')]:
    setattr(IpcDelayTest, _name, None)


def violation(name, reason, build):
    def test(self):
        self.beat([PROBE])
        self.assertEqual(self.faults, [])
        self.raw(build(self), reason)
    setattr(BindingRegressionTest, 'test_violation_' + name, test)


for name, reason, build in (
        ('magic', 'FRAME_INVALID', lambda t: t.beat_bytes(magic=b'XXXX')),
        ('version', 'FRAME_INVALID', lambda t: t.beat_bytes(version=1)),
        ('oversize', 'FRAME_INVALID', lambda t: t.beat_bytes(payload=b'x' * 4001)),
        ('heartbeat_json', 'FRAME_INVALID', lambda t: t.beat_bytes(payload=b'{')),
        ('graph_nine', 'FRAME_INVALID', lambda t: t.beat_bytes(payload=heartbeat_payload(
            time.monotonic_ns() - 1000, [gid(PREFIX_A, i).hex() for i in range(1, 10)], []))),
        ('seq_gap', 'SEQ', lambda t: t.beat_bytes(seq=t.frame_seq + 2)),
        ('seq_repeat', 'SEQ', lambda t: t.beat_bytes(seq=t.frame_seq)),
        ('instance', 'INSTANCE_CHANGED', lambda t: t.beat_bytes(instance=8)),
        ('stale', 'STALE_FRAME', lambda t: t.beat_bytes(rx_mono=time.monotonic_ns() - 1_500_000_000)),
        ('future', 'STALE_FRAME', lambda t: t.beat_bytes(rx_mono=time.monotonic_ns() + 200_000_000)),
        ('ingest_error', 'INGEST_ERROR', lambda t: t.beat_bytes(kind=4, payload=b'INVALID_GRAPH')),
        ('dropped', 'INGEST_ERROR', lambda t: t.beat_bytes(payload=heartbeat_payload(
            time.monotonic_ns() - 1000, [HEALTH.hex()], [PROBE.hex()], dropped=1)))):
    violation(name, reason, build)
for _name in [n for n in dir(BindingRegressionTest) if n.startswith('test_violation_')]:
    setattr(IpcDelayTest, _name, None)


if __name__ == '__main__':
    unittest.main(verbosity=2)
