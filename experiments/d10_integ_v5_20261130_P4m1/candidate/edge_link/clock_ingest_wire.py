"""수신부와 Central 사이의 v2 바이트 스트림 계약."""

from dataclasses import dataclass
import json
import struct

HEADER = struct.Struct('<4sBBHQQqqq24sI')
MAGIC = b'D5CK'
VERSION = 2
HEALTH, PROBE, HEARTBEAT, INGEST_ERROR = range(1, 5)
MAX_PAYLOAD = 4000
MAX_BUFFER = 64 * 1024
ZERO_GID = bytes(24)


@dataclass(frozen=True)
class Frame:
    type: int
    ingest_instance: int
    frame_seq: int
    rx_mono_ns: int
    rx_wall_ns: int
    source_ts_ns: int
    writer_gid: bytes
    payload: bytes


class FrameError(Exception):
    """형식 위반 뒤에는 그 스트림의 경계를 다시 신뢰할 수 없다."""


def valid_writer_gid(gid: bytes) -> bool:
    # Fast DDS의 GUID 16바이트 뒤 8바이트 패딩을 검사한다. 인증은 별도 계층이다.
    return isinstance(gid, bytes) and len(gid) == 24 and gid != ZERO_GID and gid[16:] == bytes(8)


def decode_heartbeat(frame: Frame) -> tuple[int, dict]:
    """폐기 계수와 그래프를 분리한다. 그래프의 시각과 GID 판정은 ClockBinding에 맡긴다."""
    if frame.type != HEARTBEAT:
        raise FrameError('not a heartbeat')
    try:
        value = json.loads(frame.payload.decode('utf-8'))
    except (ValueError, RecursionError) as exc:
        raise FrameError('invalid heartbeat payload') from exc
    if not isinstance(value, dict):
        raise FrameError('invalid heartbeat payload')
    dropped, graph = value.get('dropped'), value.get('graph')
    if type(dropped) is not int or not 0 <= dropped < 2**64 or not isinstance(graph, dict):
        raise FrameError('invalid heartbeat payload')
    return dropped, graph


class FrameDecoder:
    def __init__(self):
        self._buffer = bytearray()
        self._failed = False

    def feed(self, data: bytes) -> list[Frame]:
        if self._failed:
            raise FrameError('decoder closed')
        try:
            return self._decode(data)
        except FrameError:
            self._failed = True
            self._buffer.clear()
            raise

    def _decode(self, data: bytes) -> list[Frame]:
        if len(data) > MAX_BUFFER - len(self._buffer):
            raise FrameError('receive buffer limit')
        self._buffer.extend(data)
        offset, frames = 0, []
        while len(self._buffer) - offset >= HEADER.size:
            magic, version, kind, flags, instance, seq, mono, wall, source, gid, size = (
                HEADER.unpack_from(self._buffer, offset)
            )
            if (magic, version, flags) != (MAGIC, VERSION, 0) or kind not in range(1, 5):
                raise FrameError('invalid header')
            if size > MAX_PAYLOAD:
                raise FrameError('payload limit')
            if (not valid_writer_gid(gid) if kind in (HEALTH, PROBE) else gid != ZERO_GID):
                raise FrameError('invalid writer GID')
            start = offset + HEADER.size
            end = start + size
            if end > len(self._buffer):
                break
            frames.append(Frame(kind, instance, seq, mono, wall, source, gid, bytes(self._buffer[start:end])))
            offset = end
        # 한 번에 소비한 앞부분만 제거해 원문의 HMAC 입력 바이트를 유지한다.
        del self._buffer[:offset]
        return frames
