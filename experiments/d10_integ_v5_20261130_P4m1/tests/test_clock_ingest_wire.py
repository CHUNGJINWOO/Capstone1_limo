"""프레임 계약의 경계와 언어 간 바이트 일치를 검사한다."""

import os
from pathlib import Path
import sys
import unittest

from clock_ingest_wire import (
    decode_heartbeat, Frame, FrameDecoder, FrameError, HEADER, HEALTH, MAX_BUFFER, PROBE, ZERO_GID,
)

GID = bytes(range(1, 17)) + bytes(8)


def packet(kind=HEALTH, payload=b'x', **overrides):
    values = dict(magic=b'D5CK', version=2, kind=kind, flags=0, instance=7, seq=1,
                  mono=1, wall=2, source=-3, gid=GID, size=len(payload))
    return HEADER.pack(*{**values, **overrides}.values()) + payload


class Wire(unittest.TestCase):
    def test_w1_fragmented_and_coalesced(self):
        a, b = packet(payload=b'a\x00b'), packet(kind=PROBE, payload=b'z', seq=2)
        decoder, frames = FrameDecoder(), []
        for byte in a + b:
            frames.extend(decoder.feed(bytes([byte])))
        self.assertEqual(frames, FrameDecoder().feed(a + b))
        self.assertEqual(frames[0].payload, b'a\x00b')
        self.assertEqual([frame.frame_seq for frame in frames], [1, 2])

    def test_w2_bad_header_and_receive_limit_are_terminal(self):
        for overrides in (
            dict(magic=b'BAD!'), dict(version=1), dict(kind=5), dict(flags=1), dict(size=4001),
            dict(gid=ZERO_GID), dict(gid=GID[:-1] + b'x'), dict(kind=3), dict(kind=4),
        ):
            with self.subTest(overrides=overrides):
                decoder = FrameDecoder()
                with self.assertRaises(FrameError):
                    # kind은 전용 인자로 넘겨 헤더의 종류 자체도 시험한다.
                    decoder.feed(packet(**overrides))
                with self.assertRaises(FrameError):
                    decoder.feed(packet())
        decoder = FrameDecoder()
        self.assertEqual(decoder.feed(packet()[:1]), [])
        with self.assertRaises(FrameError):
            decoder.feed(bytes(MAX_BUFFER))

    def test_w3_cpp_fixture(self):
        fixture = Path(os.environ['CLOCK_INGEST_FIXTURE'])
        wire = fixture.read_bytes()
        self.assertEqual(HEADER.size, 76)
        expected = Frame(PROBE, 0x1020304050607080, 0x1122334455667788, 123456789,
                         1700000000000000000, -42, GID, b'a\x00b')
        self.assertEqual(FrameDecoder().feed(wire), [expected])
        self.assertEqual(wire, packet(PROBE, b'a\x00b', instance=expected.ingest_instance,
                                     seq=expected.frame_seq, mono=expected.rx_mono_ns,
                                     wall=expected.rx_wall_ns, source=expected.source_ts_ns))

    def test_heartbeat_drop_counter_and_graph_shape(self):
        for payload in (b'{', b'[]', b'{"dropped":true,"graph":{}}', b'{"dropped":2,"graph":[]}'):
            frame, = FrameDecoder().feed(packet(3, payload, gid=ZERO_GID))
            with self.assertRaises(FrameError):
                decode_heartbeat(frame)
        frame, = FrameDecoder().feed(packet(3, b'{"dropped":2,"graph":{}}', gid=ZERO_GID))
        self.assertEqual(decode_heartbeat(frame), (2, {}))


if __name__ == '__main__':
    # 직접 실행과 discovery 모두 실제 검증을 수행한다. 검사가 비면 종료 1이다.
    result = unittest.main(exit=False).result
    sys.exit(not (result.testsRun > 0 and result.wasSuccessful()))
