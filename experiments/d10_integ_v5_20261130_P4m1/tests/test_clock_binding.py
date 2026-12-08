"""서명·그래프·프레임 경계와 기존 Monitor의 실제 추정 불변을 오프라인으로 확인한다."""

from dataclasses import replace
import sys
import unittest

from clock_binding import ClockBinding, Decision, PATH_FAILED, SESSION_CHANGED
from clock_ingest_wire import Frame, FrameDecoder, HEALTH, HEARTBEAT, INGEST_ERROR, ZERO_GID
from sync_monitor import SyncConfig, SyncMonitor, sign_clock_health

KEY = bytes(range(32))  # 단위 시험 전용 합성 키
ROBOT, BOOT, SESSION = 'mock', 'edge-boot', '0123456789abcdef'
NS = 1_000_000_000
MS = 1_000_000
WALL = 1_700_000_000 * NS
PREFIX = bytes(range(1, 13))
HEALTH_GID = PREFIX + b'AAAA' + bytes(8)
PROBE_GID = PREFIX + b'BBBB' + bytes(8)
SWAP_GID = PREFIX + b'CCCC' + bytes(8)
OTHER_GID = PREFIX[:-1] + b'Z' + b'BBBB' + bytes(8)
CHRONY = '7F7F0101,,10,1699999999,0,0,0.00005,0,0,0.1,0.001,0.0003,8,Normal'


def signed(**fields):
    return sign_clock_health(dict(robot_id=ROBOT, boot_id=BOOT, session_id=SESSION, **fields), KEY)


def graph(health=(HEALTH_GID,), probe=(PROBE_GID,), taken=NS):
    return dict(taken_mono_ns=taken, health=[x.hex() for x in health], probe=[x.hex() for x in probe])


def hb(seq=1, mono=NS, instance=10):
    return Frame(HEARTBEAT, instance, seq, mono, WALL, 0, ZERO_GID, b'')


class Binding(unittest.TestCase):
    def setUp(self):
        self.binding = ClockBinding(KEY, ROBOT)
        self.health = signed(role='edge')
        self.probe = signed()
        self.assertIsNone(self.binding.update_graph(graph(), NS))

    def pin_health(self):
        self.assertEqual(self.binding.check_health(self.health, HEALTH_GID, NS), Decision(True, None))
        self.binding.commit_health(self.health, HEALTH_GID)

    def pin_probe(self):
        self.pin_health()
        self.assertTrue(self.binding.check_probe(self.probe, PROBE_GID, NS).accept)
        self.binding.commit_probe(self.probe, PROBE_GID)

    def test_b1_b2_bad_signature_then_first_valid_health(self):
        bad = dict(self.health, hmac_hex='0' * 64)
        self.assertEqual(self.binding.check_health(bad, HEALTH_GID, NS),
                         Decision(False, 'EDGE_HEALTH_AUTH_FAILED'))
        self.assertIsNone(self.binding.latched)
        self.assertTrue(self.binding.check_health(self.health, HEALTH_GID, NS).accept)
        self.assertEqual(self.binding.check_probe(self.probe, PROBE_GID, NS).reason, 'PROBE_NO_EDGE_SESSION')
        self.binding.commit_health(self.health, HEALTH_GID)
        self.assertTrue(self.binding.check_probe(self.probe, PROBE_GID, NS).accept)

    def test_b3_b4_health_identity_changes(self):
        for fields, gid in (({}, OTHER_GID), ({'session_id': 'a' * 16}, HEALTH_GID),
                            ({'boot_id': 'restart'}, HEALTH_GID)):
            with self.subTest(fields=fields, gid=gid):
                self.setUp()
                self.pin_health()
                msg = sign_clock_health(dict(self.health, **fields), KEY)
                self.assertEqual(self.binding.check_health(msg, gid, NS), Decision(False, SESSION_CHANGED))
                self.assertEqual(self.binding.latched, SESSION_CHANGED)

    def test_b5_probe_without_health_does_not_latch(self):
        self.assertEqual(self.binding.check_probe(self.probe, PROBE_GID, NS),
                         Decision(False, 'PROBE_NO_EDGE_SESSION'))
        self.assertIsNone(self.binding.latched)

    def test_b6_other_participant_before_commit(self):
        self.pin_health()
        self.assertEqual(self.binding.check_probe(self.probe, OTHER_GID, NS), Decision(False, SESSION_CHANGED))

    def test_b7_b12_changed_probe_keeps_first_reason(self):
        self.pin_probe()
        self.assertEqual(self.binding.check_probe(self.probe, SWAP_GID, NS), Decision(False, SESSION_CHANGED))
        self.assertEqual(self.binding.on_stream_end(), SESSION_CHANGED)
        self.assertEqual(self.binding.check_health(self.health, HEALTH_GID, NS), Decision(False, SESSION_CHANGED))

    def test_b8_signed_missing_malformed_or_mismatched_session(self):
        for session in (None, 'BAD', 'a' * 16):
            with self.subTest(session=session):
                self.setUp()
                self.pin_health()
                msg = dict(self.probe)
                if session is None:
                    del msg['session_id']
                else:
                    msg['session_id'] = session
                msg = sign_clock_health(msg, KEY)
                self.assertEqual(self.binding.check_probe(msg, PROBE_GID, NS), Decision(False, SESSION_CHANGED))

    def test_b9_b10_bad_signature_and_session_modified_after_signing(self):
        self.pin_health()
        for bad in (dict(self.probe, hmac_hex='0' * 64), dict(self.probe, session_id='a' * 16)):
            self.assertEqual(self.binding.check_probe(bad, PROBE_GID, NS), Decision(False, 'PROBE_AUTH_FAILED'))
            self.assertIsNone(self.binding.latched)

    def test_b11_probe_cannot_be_health_writer(self):
        self.pin_health()
        self.assertEqual(self.binding.check_probe(self.probe, HEALTH_GID, NS),
                         Decision(False, PATH_FAILED + 'FRAME_INVALID'))

    def test_b15_invalid_gids_cannot_pin(self):
        for invalid in (ZERO_GID, HEALTH_GID[:16], HEALTH_GID[:-1] + b'x'):
            with self.subTest(gid=invalid):
                self.setUp()
                self.assertEqual(self.binding.check_health(self.health, invalid, NS),
                                 Decision(False, PATH_FAILED + 'FRAME_INVALID'))

    def test_g1_g2_hold_discards_and_times_from_receipt(self):
        self.binding.update_graph(graph(health=()), NS)
        self.binding.check_stream(replace(hb(), type=HEALTH, writer_gid=HEALTH_GID), NS + 200 * MS)
        self.assertFalse(self.binding.check_health(self.health, HEALTH_GID, NS + 200 * MS).accept)
        # 지연된 첫 표본은 보관하지 않는다. 뒤의 그래프가 그 표본을 Monitor에 넣지도 않는다.
        self.binding.update_graph(graph(taken=NS), NS + 200 * MS)
        self.assertEqual(self.binding.check_probe(self.probe, PROBE_GID, NS + 200 * MS).reason,
                         'PROBE_NO_EDGE_SESSION')
        self.assertTrue(self.binding.check_health(self.health, HEALTH_GID, NS + 200 * MS).accept)

        self.setUp()
        for seq, elapsed in enumerate((0, 250, 501), 1):
            now = NS + elapsed * MS
            self.binding.check_stream(replace(hb(seq, now), type=HEALTH, writer_gid=HEALTH_GID),
                                      now + 10 * MS)
            self.binding.update_graph(graph(health=(), taken=now), now + 10 * MS)
            self.assertFalse(self.binding.check_health(self.health, HEALTH_GID, now + 10 * MS).accept)
        self.assertEqual(self.binding.latched, PATH_FAILED + 'GRAPH_MISMATCH')

    def test_g3_g4_duplicates_hold_from_graph_taken(self):
        entries = (HEALTH_GID, OTHER_GID)
        for elapsed in (0, 250, 500):
            stamp = NS + elapsed * MS
            self.assertIsNone(self.binding.update_graph(graph(health=entries, taken=stamp), stamp))
            self.assertFalse(self.binding.check_health(self.health, HEALTH_GID, stamp).accept)
        stamp = NS + 501 * MS
        self.assertEqual(self.binding.update_graph(graph(health=entries, taken=stamp), stamp), SESSION_CHANGED)
        self.setUp()
        self.binding.update_graph(graph(health=entries), NS)
        self.assertIsNone(self.binding.update_graph(graph(taken=NS + MS), NS + MS))
        self.assertTrue(self.binding.check_health(self.health, HEALTH_GID, NS + MS).accept)

    def test_g5_g6_g7_fixed_writer_and_stale_graph(self):
        self.pin_health()
        self.assertIsNone(self.binding.update_graph(graph(health=(), taken=NS + MS), NS + MS))
        self.assertFalse(self.binding.check_health(self.health, HEALTH_GID, NS + MS).accept)
        self.assertIsNone(self.binding.latched)
        self.assertEqual(self.binding.update_graph(graph(health=(HEALTH_GID, OTHER_GID),
                                                         taken=NS + 2 * MS), NS + 2 * MS), SESSION_CHANGED)
        self.setUp()
        self.assertFalse(self.binding.check_health(self.health, HEALTH_GID, NS + 301 * MS).accept)
        self.assertIsNone(self.binding.latched)
        self.pin_health()
        self.assertEqual(self.binding.update_graph(graph(health=(OTHER_GID,), taken=NS + MS),
                                                   NS + MS), SESSION_CHANGED)

    def test_p1_p2_p3_s4_disconnect_partial_frame_and_heartbeat_rx(self):
        self.pin_probe()
        self.assertEqual(self.binding.on_stream_end('ECONNRESET'), PATH_FAILED + 'EOF')
        self.assertFalse(self.binding.check_probe(self.probe, PROBE_GID, NS).accept)
        fresh = ClockBinding(KEY, ROBOT)
        self.assertEqual(fresh.check_probe(self.probe, PROBE_GID, NS).reason, 'PROBE_NO_EDGE_SESSION')
        decoder = FrameDecoder()
        self.assertEqual(decoder.feed(b'D5C'), [])
        self.assertEqual(fresh.on_stream_end(), PATH_FAILED + 'EOF')
        self.setUp()
        self.assertIsNone(self.binding.check_alive(NS + 100 * NS))  # 첫 생존 시한은 연결부 미결정
        self.assertIsNone(self.binding.check_stream(hb(), NS + 900 * MS))
        self.assertIsNone(self.binding.check_alive(NS + NS))
        self.assertEqual(self.binding.check_alive(NS + NS + 1), PATH_FAILED + 'HEARTBEAT_TIMEOUT')

    def test_p4_p5_p6_s3_stream_replay_and_time_bounds(self):
        for frame, now, expected in (
            (hb(instance=20, seq=2), NS, 'INSTANCE_CHANGED'), (hb(), NS, 'SEQ'),
            (hb(seq=3), NS, 'SEQ'), (hb(seq=0), NS, 'SEQ'),
            (hb(seq=2, mono=NS - 1), NS, 'STALE_FRAME'),
            (hb(seq=2), 2 * NS + 1, 'STALE_FRAME'),
            (hb(seq=2, mono=NS + 50 * MS + 1), NS, 'STALE_FRAME'),
        ):
            with self.subTest(expected=expected):
                self.setUp()
                self.pin_probe()
                self.assertIsNone(self.binding.check_stream(hb(), NS))
                self.assertEqual(self.binding.check_stream(frame, now), PATH_FAILED + expected)
                self.assertIsNone(self.binding._probe_gid)
        fresh = ClockBinding(KEY, ROBOT)
        self.assertEqual(fresh.check_stream(hb(seq=2), NS), PATH_FAILED + 'SEQ')

    def test_p7_p8_ingest_error_and_graph_bounds(self):
        self.assertEqual(self.binding.check_stream(replace(hb(), type=INGEST_ERROR), NS),
                         PATH_FAILED + 'INGEST_ERROR')
        self.setUp()
        self.assertEqual(self.binding.update_graph(graph(health=(HEALTH_GID,) * 9), NS),
                         PATH_FAILED + 'FRAME_INVALID')
        self.setUp()
        self.assertEqual(self.binding.on_stream_end('FRAME_INVALID'), PATH_FAILED + 'FRAME_INVALID')


class MonitorRegression(unittest.TestCase):
    def setUp(self):
        self.binding = ClockBinding(KEY, ROBOT)
        self.monitor = SyncMonitor(SyncConfig(robot_id=ROBOT, central_session_id='central'), KEY)
        self.binding.update_graph(graph(), NS)
        common = dict(robot_id=ROBOT, seq=1, wall_ns=WALL, mono_ns=NS,
                      boottime_ns=NS, chrony_csv=CHRONY)
        central = sign_clock_health(dict(common, role='central', sender_id='central_clock',
                                         boot_id='central-boot', session_id='central'), KEY)
        edge = sign_clock_health(dict(common, role='edge', sender_id='edge_clock',
                                      boot_id=BOOT, session_id=SESSION), KEY)
        self.assertIsNone(self.monitor.update_central(central, NS))
        self.assertTrue(self.binding.check_health(edge, HEALTH_GID, NS).accept)
        self.assertIsNone(self.monitor.update_edge_health(edge, NS))
        self.binding.commit_health(edge, HEALTH_GID)

    def reply(self, bias=0, session=SESSION, bad_nonce=False):
        mono = NS + 5 * MS
        request = self.monitor.issue_probe(mono, WALL + 5 * MS)
        if bad_nonce:
            request['probe_nonce'] ^= 1
        body = dict(robot_id=ROBOT, boot_id=BOOT, session_id=session, central_session_id='central',
                    seq=request['seq'], probe_nonce=request['probe_nonce'],
                    t2_e_mono_ns=mono + MS, t3_e_mono_ns=mono + 2 * MS,
                    t2_e_wall_ns=WALL + 6 * MS + bias, t3_e_wall_ns=WALL + 7 * MS + bias)
        return sign_clock_health(body, KEY)

    def deliver(self, reply, gid):
        # 테스트 연결부도 실제 순서를 따른다. 거부된 표본은 nonce나 추정 상태를 소비하지 않는다.
        if reply['central_session_id'] != self.monitor.cfg.central_session_id:
            return 'PROBE_SESSION_MISMATCH'
        decision = self.binding.check_probe(reply, gid, NS + 10 * MS)
        if not decision.accept:
            return decision.reason
        result = self.monitor.on_probe_reply(reply, NS + 8 * MS, WALL + 8 * MS)
        if result is None:
            self.binding.commit_probe(reply, gid)
        return result

    def test_b13_b14a_b14b_five_ms_does_not_change_monitor(self):
        for case, gid, session in (
            ('B13', OTHER_GID, 'f' * 16), ('B14a', OTHER_GID, SESSION), ('B14b', SWAP_GID, SESSION),
        ):
            with self.subTest(case=case):
                self.setUp()
                self.assertIsNone(self.deliver(self.reply(), PROBE_GID))
                before = self.monitor.last_probe
                decision = self.monitor.evaluate(NS + 10 * MS)
                bounds = self.monitor.last_bounds
                self.assertTrue(decision.ok, decision.reason)
                reply = self.reply(5 * MS, session)
                self.assertIn(reply['seq'], self.monitor.pending_probes)
                self.assertEqual(self.deliver(reply, gid), SESSION_CHANGED)
                self.assertEqual(self.binding.latched, SESSION_CHANGED)
                self.assertIs(self.monitor.last_probe, before)
                self.assertEqual(self.monitor.last_probe.seq, before.seq)
                self.assertEqual(self.monitor.last_probe.t2_e_mono_ns, before.t2_e_mono_ns)
                self.assertIn(reply['seq'], self.monitor.pending_probes)
                after = self.monitor.evaluate(NS + 10 * MS)
                self.assertEqual(after.offset_ns, decision.offset_ns)
                self.assertEqual(self.monitor.last_bounds, bounds)
                print(f'{case}: last_probe identity/seq={before.seq}, offset_ns={after.offset_ns} unchanged')

    def test_b16_valid_first_and_next_writer(self):
        self.assertIsNone(self.deliver(self.reply(), PROBE_GID))
        first = self.monitor.last_probe
        self.assertEqual(self.binding._probe_gid, PROBE_GID)
        self.assertIsNone(self.deliver(self.reply(), PROBE_GID))
        self.assertEqual(self.monitor.last_probe.seq, first.seq + 1)
        self.assertIsNone(self.binding.latched)

    def test_b17_wrong_nonce_never_pins_first_writer(self):
        bad = self.reply(bad_nonce=True)
        self.assertEqual(self.deliver(bad, PROBE_GID), 'PROBE_NONCE_MISMATCH')
        self.assertIsNone(self.binding._probe_gid)
        self.assertIsNone(self.monitor.last_probe)
        self.assertIsNone(self.deliver(self.reply(), PROBE_GID))
        self.assertEqual(self.binding._probe_gid, PROBE_GID)

    def test_f1_f2_offline_monitor_age_uses_receipt_not_processing(self):
        # 연결부가 전달해야 할 t4를 명시한다. 실제 IPC/콜백 연결 시험은 Claude-03 범위다.
        reply = self.reply()
        rx, process = NS + 8 * MS, NS + 908 * MS
        self.binding.update_graph(graph(taken=process), process)
        self.assertTrue(self.binding.check_probe(reply, PROBE_GID, process).accept)
        self.assertIsNone(self.monitor.on_probe_reply(reply, rx, WALL + 8 * MS))
        self.binding.commit_probe(reply, PROBE_GID)
        self.assertEqual(self.monitor.last_probe.t4_c_mono_ns, rx)
        self.assertEqual(process - self.monitor.last_probe.t4_c_mono_ns, 900 * MS)

        # 다른 샘플도 갱신해 probe 만료 이유만 분리한다.
        check = rx + 2 * NS
        for method, role, boot, session in (
            (self.monitor.update_central, 'central', 'central-boot', 'central'),
            (self.monitor.update_edge_health, 'edge', BOOT, SESSION),
        ):
            msg = dict(robot_id=ROBOT, seq=2, wall_ns=WALL + 2 * NS,
                       mono_ns=3 * NS, boottime_ns=3 * NS, chrony_csv=CHRONY,
                       role=role, sender_id=role + '_clock', boot_id=boot, session_id=session)
            self.assertIsNone(method(sign_clock_health(msg, KEY), 3 * NS))
        self.assertTrue(self.monitor.evaluate(check).ok)
        self.assertEqual(self.monitor.evaluate(check + 1).reason, 'CLOCK_PROBE_EXPIRED')


if __name__ == '__main__':
    # 직접 실행과 discovery 모두 실제 검증을 수행한다. 검사가 비면 종료 1이다.
    result = unittest.main(exit=False).result
    sys.exit(not (result.testsRun > 0 and result.wasSuccessful()))
