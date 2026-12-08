"""4C 단위 시험용 도구: 인계 v3 §5의 프레임 형식과 **시험 대역(test double)**.

여기의 FrameDecoder·FakeBinding은 제품 코드가 아니다. 실제 해석기·결속(별도 담당 clock_ingest_wire·clock_binding)이 없는 동안
연결부(clock_channel·central_net)가 인터페이스 계약대로 동작하는지만 확인한다. 이 시험이 통과해도 결속 규칙(R1–R6)이 검증된 것이
아니다 — 그것은 실제 모듈의 단위 시험과 test_4c_integration.py가 맡는다. 시계: 모든 *_ns는 CLOCK_MONOTONIC(벽시각은 *_wall_ns).
"""
import json
import struct
from typing import NamedTuple, Optional

HEADER = struct.Struct('<4sBBHQQqqq24sI')      # magic, version, type, flags, instance, seq, rx_mono, rx_wall, source_ts, gid, len
PATH = 'EDGE_EVIDENCE_PATH_FAILED'


class Frame(NamedTuple):
    type: int
    ingest_instance: int
    frame_seq: int
    rx_mono_ns: int
    rx_wall_ns: int
    source_ts_ns: int
    writer_gid: bytes
    payload: bytes


class FrameError(Exception):
    pass


def decode_heartbeat(frame):
    """대역: (dropped, graph). 형식이 어긋나면 FrameError."""
    try:
        body = json.loads(frame.payload)
        dropped, graph = body['dropped'], body['graph']
    except (ValueError, KeyError, TypeError) as exc:
        raise FrameError('heartbeat') from exc
    if type(dropped) is not int or dropped < 0 or not isinstance(graph, dict) or 'taken_mono_ns' not in graph:
        raise FrameError('heartbeat')
    return dropped, graph


def pack(kind, seq, rx_mono, payload=b'', gid=bytes(24), instance=7, rx_wall=None, version=2, magic=b'D5CK'):
    return HEADER.pack(magic, version, kind, 0, instance, seq, rx_mono, rx_wall if rx_wall is not None else rx_mono, 0, gid,
                       len(payload)) + payload


def heartbeat_payload(taken_mono_ns, health=(), probe=(), dropped=0):
    return json.dumps({'dropped': dropped, 'graph': {'taken_mono_ns': taken_mono_ns, 'health': list(health), 'probe': list(probe)}}).encode()


class FakeDecoder:
    def __init__(self):
        self.buf = b''

    def feed(self, data):
        self.buf += data
        out = []
        while len(self.buf) >= HEADER.size:
            magic, version, kind, flags, inst, seq, rx_m, rx_w, src, gid, length = HEADER.unpack_from(self.buf)
            if magic != b'D5CK' or version != 2 or flags or length > 4000:
                raise FrameError('header')
            if len(self.buf) < HEADER.size + length:
                break
            out.append(Frame(kind, inst, seq, rx_m, rx_w, src, gid, self.buf[HEADER.size:HEADER.size + length]))
            self.buf = self.buf[HEADER.size + length:]
        return out


class Decision(NamedTuple):
    accept: bool
    reason: Optional[str]


class FakeBinding:
    """호출을 기록하고, 시험이 정한 답을 돌려준다. decide(kind, msg, gid) -> Decision 또는 래치 사유 문자열."""

    def __init__(self, decide=None):
        self.decide = decide or (lambda kind, msg, gid: Decision(True, None))
        self.latched = None
        self.calls = []
        self.stream_reason = self.graph_reason = self.alive_reason = None

    def _latch(self, why):
        self.latched = self.latched or why
        return why

    def check_stream(self, frame, now):
        self.calls.append(('stream', frame.frame_seq))
        return self._latch(self.stream_reason) if self.stream_reason else None

    def update_graph(self, graph, now):
        self.calls.append(('graph', graph['taken_mono_ns']))
        return self._latch(self.graph_reason) if self.graph_reason else None

    def check_alive(self, now):
        self.calls.append(('alive', now))
        return self._latch(self.alive_reason) if self.alive_reason else None

    def on_stream_end(self, detail='EOF'):
        return self._latch(PATH + (':FRAME_INVALID' if detail == 'FRAME_INVALID' else ':EOF'))

    def _check(self, kind, msg, gid):
        self.calls.append(('check_' + kind, msg.get('seq')))
        d = self.decide(kind, msg, gid)
        if isinstance(d, str):
            self._latch(d)
            return Decision(False, d)
        return d

    def check_health(self, msg, gid, now):
        return self._check('health', msg, gid)

    def check_probe(self, msg, gid, now):
        return self._check('probe', msg, gid)

    def commit_health(self, msg, gid):
        self.calls.append(('commit_health', msg.get('seq')))

    def commit_probe(self, msg, gid):
        self.calls.append(('commit_probe', msg.get('seq')))

    def of(self, name):
        return [c[1] for c in self.calls if c[0] == name]
