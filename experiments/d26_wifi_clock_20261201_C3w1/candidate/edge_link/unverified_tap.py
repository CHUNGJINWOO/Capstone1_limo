"""[12-01 후보] 시계·센서 관문 **앞**의 원본 바이트를 기록 전용 프로세스로 복사하는 단방향 통로(기본 꺼짐).

원칙(기록과 주행 승인의 분리):
  - 보내기만 한다. 응답을 읽지 않으며, 이 통로의 어떤 결과도 관문·권한·명령에 영향을 주지 않는다.
  - 비차단. 기록기가 없거나 밀리면 그 표본을 버리고 개수만 센다(관측 경로가 안전 경로를 늦추지 않게).
  - 예외를 밖으로 내지 않는다.
  - 받는 쪽(unverified_recorder.py)은 ROS 그래프에 발행하지 않는다. 기록 토픽은 '/unverified/…'이며 지도·주행 입력이 아니다.
형식(datagram 하나 = 표본 하나): 'UVT1' | rx_wall_ns u64 | gate u8(0 닫힘,1 열림,2 시계감시 없음) | 토픽 길이 u8 | 사유 길이 u8 | 토픽 | 사유 | CDR 바이트
"""
import os
import socket
import struct
import time

HEAD = struct.Struct('<4sQBBB')
MAGIC = b'UVT1'
MAX_DATAGRAM = 200_000                      # 압축 Depth(~55~100 KB)까지. 원본 영상은 보내지 않는다.


def pack(topic, data, gate, reason, rx_ns):
    t, r = topic.encode()[:200], reason.encode()[:200]
    return HEAD.pack(MAGIC, rx_ns, gate, len(t), len(r)) + t + r + data


def unpack(blob):
    magic, rx, gate, nt, nr = HEAD.unpack_from(blob)
    if magic != MAGIC or len(blob) < HEAD.size + nt + nr:
        raise ValueError('BAD_DATAGRAM')
    o = HEAD.size
    return blob[o:o + nt].decode(), bytes(blob[o + nt + nr:]), gate, blob[o + nt:o + nt + nr].decode(), rx


class Tap:
    def __init__(self, path):
        self.path = path
        self.sock = None
        self.counts = {'sent': 0, 'dropped': 0, 'oversize': 0, 'error': 0}
        self.disabled = ''
        if path:
            self.disabled = self._bad_path(path)       # [r2] 남의 수신자·긴 경로에는 보내지 않는다
        if path and not self.disabled:
            self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            try:
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)   # 커널 상한까지만 적용된다
            except OSError:
                pass

    @staticmethod
    def _bad_path(path):
        """소켓 폴더는 내 소유이고 남에게 권한이 없어야 한다(공유 폴더의 다른 수신자에게 센서를 보내지 않게)."""
        if len(path.encode()) > 107:
            return 'PATH_TOO_LONG'
        try:
            st = os.stat(os.path.dirname(path) or '.')
        except OSError:
            return 'NO_DIRECTORY'
        return '' if st.st_uid == os.getuid() and not (st.st_mode & 0o077) else 'DIRECTORY_NOT_PRIVATE'

    def status(self):
        """운영자가 '조용한 전량 손실'을 보게 하는 값(상태 기록에 싣는다)."""
        return None if self.sock is None and not self.disabled else {'disabled': self.disabled, **self.counts}

    def send(self, topic, data, gate_ok, reason):
        if self.sock is None:
            return
        try:
            blob = pack(topic, bytes(data), 2 if gate_ok is None else int(bool(gate_ok)), reason or '', time.time_ns())
            if len(blob) > MAX_DATAGRAM:
                self.counts['oversize'] += 1
                return
            self.sock.sendto(blob, self.path)
            self.counts['sent'] += 1
        except (BlockingIOError, ConnectionRefusedError, FileNotFoundError, OSError):
            self.counts['dropped'] += 1
        except Exception:                      # 관측 경로의 어떤 오류도 호출자에게 전파하지 않는다
            self.counts['error'] += 1
