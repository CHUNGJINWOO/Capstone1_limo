"""D5 두 프로세스 인계용 로컬 IPC 형식(AF_UNIX 스트림) — central_net(UDP 참가자) ↔ central_local(SHM 참가자).

무엇: Fast DDS는 한 프로세스에서 기본 XML 프로파일을 하나만 읽는다(D2 시험 FAIL `local_participant_no_udp_when_shm_profile`).
      그래서 Tailscale UDP 참가자와 Central-local SHM 참가자를 **별도 프로세스**로 나누고, 둘 사이에는 DDS가 아닌 이 소켓으로만 넘긴다.
      새로운 범용 Gateway가 아니다: 아래 CHANNELS에 적힌 고정 목록만, 정해진 방향으로만 전달한다.
왜 AF_UNIX 경로 소켓인가: 두 프로세스는 서로 다른 network namespace에 있을 수 있다(D3는 lo-only netns + 사설 /dev/shm).
      파일시스템 경로 소켓은 netns 경계와 무관하게 연결되고, 파일 권한(0700 폴더)과 SO_PEERCRED(상대 uid)로 접근을 좁힐 수 있다.
      이것은 같은 사용자의 다른 프로세스까지 막는 인증이 아니다(한계).
데이터 흐름: 센서(직렬화된 CDR 바이트 그대로) net→local, 속도·승인 요청 local→net. 바이트를 바꾸지 않으므로 원본 stamp·frame_id·해상도가 보존된다.
오래된 데이터 정책: 보내는 쪽 큐는 채널별 최신 N개만 남긴다(backlog 방지). 프레임에는 CLOCK_MONOTONIC 생성 시각을 싣는다
      (같은 호스트의 두 프로세스는 같은 단조 시계를 공유하므로 비교할 수 있다. 호스트 간에는 쓰지 않는다).
단위: sent_mono_ns [ns], length [byte].
"""
from __future__ import annotations

import collections
import os
import socket
import stat
import struct
import threading
import time
from typing import Callable, Dict, Optional

MAGIC = b'D5W1'
HEADER = struct.Struct('<4sBBHIq')        # magic, version, channel, reserved(0), length, sent_mono_ns
VERSION = 1

# net → local
SCAN, ODOM, TF, TF_STATIC, LDC, CAMINFO, IMU, CLOCK, SESSION, NET_STATUS = range(1, 11)
CANCEL_REQ = 11        # 분산 Watchdog: Edge 중계가 요청한 Nav2 전체 취소(취소만 가능, 목표 생성 불가)
WHEEL_ODOM = 12        # [선택] 바퀴 odometry(/odom). 게이트의 정지 확인에만 쓴다. central_net의 --wheel-odom-topic을 준 실행에서만 흐른다.
# local → net
TWIST, AUTHORITY, OPERATOR = 32, 33, 34
SUPERVISION = 35       # 분산 Watchdog: Central의 Agent 하트비트·Nav2 목표 상태·취소 응답

NAMES = {SCAN: 'scan', ODOM: 'odom', TF: 'tf', TF_STATIC: 'tf_static', LDC: 'ldc', CAMINFO: 'camera_info', IMU: 'imu',
         CLOCK: 'clock', SESSION: 'session', NET_STATUS: 'net_status', TWIST: 'twist', AUTHORITY: 'authority', OPERATOR: 'operator',
         CANCEL_REQ: 'cancel_request', SUPERVISION: 'supervision', WHEEL_ODOM: 'wheel_odom'}
UPSTREAM = frozenset(range(1, 13))
DOWNSTREAM = frozenset((TWIST, AUTHORITY, OPERATOR, SUPERVISION))
# 채널별 최대 크기[byte]: LDC1은 640×400 16UC1(512000 B) 압축본이라 원본보다 작아야 한다. 나머지는 여유를 둔 상한.
MAX_BYTES = {LDC: 600_000, SCAN: 64_000, TF: 64_000, TF_STATIC: 256_000, CAMINFO: 16_000, ODOM: 8_000, IMU: 8_000,
             CLOCK: 64, SESSION: 4_000, NET_STATUS: 16_000, TWIST: 1_000, AUTHORITY: 4_000, OPERATOR: 4_000,
             CANCEL_REQ: 500, SUPERVISION: 4_000, WHEEL_ODOM: 8_000}
# 보내는 쪽 큐 깊이: 센서는 최신 몇 개만(오래된 것은 버린다), 상태 변화 이력이 필요한 채널은 더 깊게.
DEPTH = {SCAN: 2, ODOM: 10, TF: 20, TF_STATIC: 8, LDC: 1, CAMINFO: 2, IMU: 10, CLOCK: 1, SESSION: 16, NET_STATUS: 1,
         TWIST: 1, AUTHORITY: 1, OPERATOR: 16, CANCEL_REQ: 4, SUPERVISION: 1, WHEEL_ODOM: 10}
# 전송 우선순위: 큰 Depth 프레임이 세션·TF·명령보다 먼저 나가 지연시키지 않도록 작은 채널을 먼저 비운다.
PRIORITY = (SESSION, AUTHORITY, SUPERVISION, CANCEL_REQ, TWIST, OPERATOR, NET_STATUS, CLOCK, TF, ODOM, WHEEL_ODOM, IMU, SCAN, TF_STATIC, CAMINFO, LDC)


class WireError(Exception):
    """형식 위반. 상대를 신뢰할 수 없으므로 연결을 끊는다(fail-closed)."""


def pack(channel: int, payload: bytes, sent_mono_ns: Optional[int] = None) -> bytes:
    if channel not in NAMES:
        raise WireError(f'unknown channel {channel}')
    if len(payload) > MAX_BYTES[channel]:
        raise WireError(f'{NAMES[channel]} payload too large: {len(payload)}')
    ts = time.monotonic_ns() if sent_mono_ns is None else sent_mono_ns
    return HEADER.pack(MAGIC, VERSION, channel, 0, len(payload), ts) + payload


class Parser:
    """스트림에서 프레임을 잘라낸다. allowed에 없는 채널(방향 위반 포함)은 즉시 오류."""

    def __init__(self, allowed: frozenset):
        self.allowed = allowed
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        while len(self.buf) >= HEADER.size:
            magic, ver, ch, reserved, length, ts = HEADER.unpack_from(self.buf)
            if magic != MAGIC or ver != VERSION or reserved != 0:
                raise WireError('bad header')
            if ch not in self.allowed:
                raise WireError(f'channel {ch} not allowed in this direction')
            if length > MAX_BYTES[ch]:
                raise WireError(f'{NAMES[ch]} length {length} exceeds limit')
            end = HEADER.size + length
            if len(self.buf) < end:
                return
            payload = bytes(self.buf[HEADER.size:end])
            del self.buf[:end]
            yield ch, payload, ts


class Link:
    """연결 하나의 송수신. 송신은 별도 스레드(ROS 콜백이 소켓에서 막히지 않게), 수신은 on_frame 콜백으로 넘긴다.

    server=True: central_local이 소켓 파일을 만들고 접속을 기다린다. server=False: central_net이 접속을 반복 시도한다.
    on_frame/on_state는 수신 스레드에서 호출되므로 호출자는 queue에 넣기만 하고 ROS 객체를 직접 만지지 않는다.
    """

    def __init__(self, path: str, server: bool, on_frame: Callable[[int, bytes, int], None],
                 on_state: Callable[[bool, str], None]):
        self.path, self.server = path, server
        self.on_frame, self.on_state = on_frame, on_state
        self.allowed_rx = DOWNSTREAM if not server else UPSTREAM
        # server=central_local은 net→local(UPSTREAM)을 받고, client=central_net은 local→net(DOWNSTREAM)을 받는다.
        self.sock: Optional[socket.socket] = None
        self.listener: Optional[socket.socket] = None
        self.queues: Dict[int, collections.deque] = {c: collections.deque() for c in NAMES}
        self.cv = threading.Condition()
        self.dropped = collections.Counter()
        self.sent = collections.Counter()
        self.received = collections.Counter()
        self.connected = False
        self.stop_flag = False
        self.threads = []

    def start(self) -> None:
        if self.server:
            d = os.path.dirname(self.path)
            mode = stat.S_IMODE(os.stat(d).st_mode)
            if mode & 0o077:
                raise WireError(f'socket directory must be 0700, got {oct(mode)}')
            if os.path.exists(self.path):
                raise WireError('socket path already exists (refuse to reuse)')
            self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            self.listener.bind(self.path)
            os.chmod(self.path, 0o600)
            self.listener.listen(1)
            self.listener.settimeout(0.2)
        for target in (self._rx_loop, self._tx_loop):
            t = threading.Thread(target=target, daemon=True)
            t.start()
            self.threads.append(t)

    def send(self, channel: int, payload: bytes, sent_mono_ns: Optional[int] = None) -> None:
        frame = pack(channel, payload, sent_mono_ns)
        with self.cv:
            if not self.connected:
                self.dropped[NAMES[channel] + '_not_connected'] += 1
                return                          # 끊긴 동안 쌓아 두지 않는다(재연결 backlog 방지)
            q = self.queues[channel]
            q.append(frame)
            while len(q) > DEPTH[channel]:
                q.popleft()
                self.dropped[NAMES[channel] + '_overflow'] += 1
            self.cv.notify()

    def close(self) -> None:
        self.stop_flag = True
        with self.cv:
            self.cv.notify_all()
        for s in (self.sock, self.listener):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        for t in self.threads:
            t.join(timeout=1.0)
        if self.server and os.path.exists(self.path):
            os.unlink(self.path)

    # ---- 내부 ----
    def _peer_ok(self, s: socket.socket) -> bool:
        # SO_PEERCRED: 커널이 알려주는 상대 프로세스의 (pid, uid, gid). 다른 사용자의 접속을 거부한다.
        _, uid, _ = struct.unpack('3i', s.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
        return uid == os.getuid()

    def _connect(self) -> Optional[socket.socket]:
        if self.server:
            try:
                s, _ = self.listener.accept()
            except (socket.timeout, OSError):
                return None
        else:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                s.connect(self.path)
            except OSError:
                s.close()
                time.sleep(0.2)
                return None
        if not self._peer_ok(s):
            s.close()
            self.on_state(False, 'PEER_UID_REJECTED')
            return None
        s.settimeout(0.2)
        return s

    def _drop_connection(self, why: str) -> None:
        with self.cv:
            was, self.connected = self.connected, False
            for q in self.queues.values():
                q.clear()                       # 이전 연결의 대기 프레임은 새 연결로 보내지 않는다
            s, self.sock = self.sock, None
            self.cv.notify_all()
        if s is not None:
            try:
                s.close()
            except OSError:
                pass
        if was:
            self.on_state(False, why)

    def _rx_loop(self) -> None:
        parser = None
        while not self.stop_flag:
            if self.sock is None:
                s = self._connect()
                if s is None:
                    continue
                parser = Parser(self.allowed_rx)
                with self.cv:
                    self.sock, self.connected = s, True
                    self.cv.notify_all()
                self.on_state(True, 'CONNECTED')
                continue
            s = self.sock
            try:
                data = s.recv(262144)
            except socket.timeout:
                continue
            except OSError:
                self._drop_connection('RECV_ERROR')
                continue
            if not data:
                self._drop_connection('PEER_CLOSED')
                continue
            try:
                for ch, payload, ts in parser.feed(data):
                    self.received[NAMES[ch]] += 1
                    self.on_frame(ch, payload, ts)
            except WireError as e:
                self._drop_connection('PROTOCOL_ERROR:' + str(e))

    def _next_frame(self):
        for ch in PRIORITY:
            if self.queues[ch]:
                return ch, self.queues[ch].popleft()
        return None

    def _tx_loop(self) -> None:
        while not self.stop_flag:
            with self.cv:
                item = self._next_frame() if self.connected else None
                if item is None:
                    self.cv.wait(0.1)
                    continue
                s = self.sock
            ch, frame = item
            view, deadline = memoryview(frame), time.monotonic() + 1.0
            try:
                while view:
                    try:
                        n = s.send(view)
                        view = view[n:]
                    except socket.timeout:
                        if time.monotonic() > deadline:
                            raise OSError('send stalled')   # 상대가 읽지 않으면 연결 상실로 본다
                self.sent[NAMES[ch]] += 1
            except (OSError, AttributeError):
                self._drop_connection('SEND_ERROR')
