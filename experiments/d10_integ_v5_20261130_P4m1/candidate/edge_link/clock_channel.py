"""4C 연결부: C++ 수신부(clock_ingest)의 프레임을 받아 결속 검사를 거쳐 시계 감시기에 넘긴다(central_net 안, ROS 없음).

데이터 흐름
  LIMO edge_clock_reporter ─(DDS, SROS2)→ clock_ingest(C++, 발행자 GID·수신 시각) ─(실행기가 만든 AF_UNIX socketpair)→
  ClockChannel.poll() ─ FrameDecoder(바이트 → 프레임) ─ ClockBinding(흐름·발행자·세션 검사) ─ ClockMonitorThread(오차 계산)
  장애·불일치 → on_fault(사유, 증거 폐기 여부) → central_net이 즉시 닫는다.
역할 경계: FrameDecoder·decode_heartbeat·ClockBinding은 별도 담당(Codex)의 모듈이고 여기서는 객체를 **받아서** 쓴다(인계 v3 §4와
  Codex 인계의 계약). 연결부의 의무인 검사만 여기서 한다: 송신부 버림(dropped)의 장애 처리, 프로브 응답의 **현재 Central 세션** 확인
  (결속은 Central 세션을 모른다), 생존 시한의 수신 시각 기준 재확인. 그래프 모양·항목 한도·GID 판정은 결속이 한다.
시계 기준: now와 rx_mono_ns는 모두 같은 호스트의 CLOCK_MONOTONIC[ns]다. 증거의 나이·만료는 rx_mono_ns(C++ 콜백 첫 줄)부터 재며
  이 모듈의 처리 시각으로 바꾸지 않는다. 처리 시각은 낡음 검사와 계측 기록에만 쓴다.
안전 제약
  - 결속이 수락하지 않은 증거는 그 자리에서 버린다. 보관했다가 나중에 적용하지 않는다(그래프 유예 중에도 같다).
  - 장애는 첫 사유로 한 번 래치한다. 해제 경로가 없다. 장애가 사라져도 자동 재승인·자동 주행을 하지 않는다.
  - 첫 생존 신호의 시한은 아직 정하지 않았다(측정 뒤 결정). 그때까지는 그래프를 모르므로 결속이 모든 증거를 버려 닫힌 상태다.
    기다린 시간을 기록하며 임의의 시한으로 열거나 닫지 않는다.
  - 내부 프레임에 따로 서명하지 않는다. 이 선택은 소켓 보유자가 수신부와 central_net 둘뿐일 때만 유효하다(실행기 책임 + adopt_socket).
설계 이유: ROS를 모르는 순수 객체라서 가짜 결속·가짜 수신부로 장애 처리를 통신 없이 시험할 수 있다. 읽기는 central_net의 10 ms
  타이머에서 비차단으로 해서 스레드를 늘리지 않는다(밀리면 프레임이 낡아져 결속이 닫는다 — 한도를 늘리지 않는다).
단위: *_ns [ns], *_ms [ms].
"""
from __future__ import annotations

import json
import os
import socket
import time
from typing import Any, Callable, Dict, Optional

from sync_monitor import verify_clock_health_hmac

TYPE_HEALTH, TYPE_PROBE, TYPE_HEARTBEAT, TYPE_ERROR = 1, 2, 3, 4
PATH_FAULT = 'EDGE_EVIDENCE_PATH_FAILED'
GID_BYTES = 24
PAYLOAD_MAX = 4000
READ_CHUNK = 4096                       # 해석기에 한 번에 넣는 크기. 해석기의 64 KiB 버퍼 한도를 읽기 방식 때문에 넘지 않게 한다
READS_PER_POLL = 64                     # 한 번의 타이머에서 읽는 상한(256 KiB). 실행기의 다른 일을 굶기지 않기 위한 값
WAIT_REPORT_NS = 1_000_000_000          # 첫 생존 신호를 기다리는 동안의 기록 간격(시한이 아니다)

# 승인된 **구현·검증 후보값**(2026-11-29 사용자). 실차 운용값이 아니다. ClockBinding에 명시적으로 넘겨 값의 출처를 한곳에 둔다.
# 송신 대기열 32 프레임·생존 주기 100 ms는 C++ 수신부의 값이다.
CANDIDATE_LIMITS = {
    'heartbeat_timeout_ns': 1_000_000_000,
    'graph_fresh_ns': 300_000_000,
    'hold_ns': 500_000_000,
    'frame_max_age_ns': 1_000_000_000,
    'frame_future_ns': 50_000_000,
}


def adopt_socket(fd: int) -> socket.socket:
    """실행기가 상속해 준 기술자를 읽기 전용 소켓으로 받는다. AF_UNIX 스트림이 아니면 ValueError(시작 거부).

    FD_CLOEXEC: central_net이 만드는 자식(chronyc 질의 등)에 넘어가지 않게 한다. SHUT_WR: 이 방향으로는 쓰지 않는다.
    한계: 같은 사용자의 ptrace·pidfd_getfd 권한을 가진 공격자는 막지 못한다.
    """
    if fd < 3:
        raise ValueError('CLOCK_FRAME_FD_INVALID')
    sock = socket.socket(fileno=fd)                 # 기술자가 소켓이 아니면 OSError
    if sock.family != socket.AF_UNIX or sock.type != socket.SOCK_STREAM or sock.getsockname() or sock.getpeername():
        sock.detach()
        raise ValueError('CLOCK_FRAME_FD_NOT_SOCKETPAIR')   # 경로·추상 이름이 있는 소켓은 신뢰 경계 밖이다
    os.set_inheritable(sock.fileno(), False)
    sock.setblocking(False)
    sock.shutdown(socket.SHUT_WR)
    return sock


class ClockChannel:
    """한 수신부 인스턴스에 대한 읽기·검사·전달. 수신부나 central_net이 다시 시작되면 객체도 새로 만든다(옛 상태를 잇지 않는다)."""

    def __init__(self, sock, decoder, binding, monitor, frame_error: type, decode_heartbeat: Callable[[Any], tuple],
                 event: Callable[..., None], on_fault: Callable[[str, bool], None], clock_ns: Callable[[], int] = time.monotonic_ns,
                 trace: bool = False, heartbeat_timeout_ns: int = CANDIDATE_LIMITS['heartbeat_timeout_ns']):
        self.sock, self.decoder, self.binding, self.monitor = sock, decoder, binding, monitor
        self.frame_error, self.decode_heartbeat, self.event, self.on_fault = frame_error, decode_heartbeat, event, on_fault
        self.clock_ns, self.trace, self.heartbeat_timeout_ns = clock_ns, trace, heartbeat_timeout_ns
        self.latched: Optional[str] = None
        self.opened_ns = clock_ns()
        self.first_heartbeat_ns: Optional[int] = None      # 처음 처리한 시각(측정용)
        self.last_heartbeat_rx_ns: Optional[int] = None    # 마지막 생존 신호의 **수신부 수신 시각**(시한의 시작점)
        self.next_wait_report_ns = self.opened_ns + WAIT_REPORT_NS
        self._drain_trace = True
        self.frames = {'health': 0, 'probe': 0, 'heartbeat': 0}
        self._seen_sessions, self._seen_probe_seqs = set(), set()
        event('clock_channel_open', opened_mono_ns=self.opened_ns)

    # ---- 읽기 ----
    def poll(self):
        """central_net의 10 ms 타이머에서 부른다. 막히지 않는다."""
        if self.latched is not None:
            self._drain()
            return
        try:
            self._read()
            if self.latched is None:
                self._check_alive()
        except Exception as exc:                          # 결속·해석 모듈의 예기치 않은 오류도 닫는 쪽으로
            if self.latched is not None:
                raise                                     # 닫는 처리 자체의 오류는 숨기지 않는다(프로세스 종료 = 닫힘)
            self._fail(PATH_FAULT + ':INGEST_ERROR', 'exception %s' % type(exc).__name__)

    def _read(self):
        for _ in range(READS_PER_POLL):
            try:
                data = self.sock.recv(READ_CHUNK)
            except (BlockingIOError, InterruptedError):
                return
            except OSError as exc:
                self._stream_end(type(exc).__name__)
                return
            if not data:                                   # 수신부가 끝났거나 소켓을 닫았다(남은 부분 프레임도 이 경우)
                self._stream_end('EOF')
                return
            try:
                frames = self.decoder.feed(data)
            except self.frame_error as exc:
                self._invalid(str(exc)[:80])
                return
            for index, frame in enumerate(frames):
                self._frame(frame)
                if self.latched is not None:
                    for rest in frames[index + 1:]:          # 같은 읽기에 함께 온 프레임: 처리하지 않고 도착만 남긴다
                        self._trace_unprocessed(rest)
                    return

    def _drain(self):
        """래치 뒤에는 읽어서 버린다. 결속·감시기에는 넘기지 않는다(계측 중에만 도착 사실을 남긴다)."""
        try:
            for _ in range(READS_PER_POLL):
                data = self.sock.recv(READ_CHUNK)
                if not data:
                    return
                if self.trace and self._drain_trace:
                    try:
                        for frame in self.decoder.feed(data):
                            self._trace_unprocessed(frame)
                    except self.frame_error:
                        self._drain_trace = False           # 경계를 믿을 수 없으면 기록을 멈춘다(버리기는 계속)
        except OSError:
            return

    def _trace_unprocessed(self, frame):
        """[계측] 래치 뒤에 도착한 자료 프레임의 식별값만 남긴다. 판정에 쓰지 않는다. '받지 못함'과 '닫힌 뒤 받음'을 구분한다."""
        if not self.trace or frame.type not in (TYPE_HEALTH, TYPE_PROBE):
            return
        try:
            msg = json.loads(bytes(frame.payload))
            t2, seq, session = msg.get('t2_e_mono_ns'), msg.get('seq'), str(msg.get('session_id'))[:8]
        except (ValueError, AttributeError):
            t2 = seq = session = None
        self.event('trace_drained_probe' if frame.type == TYPE_PROBE else 'trace_drained_health', rx_mono_ns=frame.rx_mono_ns,
                   t2_mono_ns=t2, seq=seq, session=session)

    def _stream_end(self, detail: str):
        self._fail(self.binding.on_stream_end() or PATH_FAULT + ':EOF', detail)

    def _invalid(self, detail: str):
        """형식 위반: 결속도 같은 사유로 닫게 알린다(경계를 더는 믿을 수 없다)."""
        self._fail(self.binding.on_stream_end('FRAME_INVALID') or PATH_FAULT + ':FRAME_INVALID', detail)

    # ---- 프레임 ----
    def _frame(self, frame):
        now = self.clock_ns()
        why = self.binding.check_stream(frame, now)       # 인스턴스·순번·수신 시각의 낡음/미래/역행(인계 v3 §5)
        if why or self.binding.latched:
            code = bytes(frame.payload[:80]).decode(errors='replace') if frame.type == TYPE_ERROR else ''
            self._fail(why or self.binding.latched, 'stream seq=%s %s' % (getattr(frame, 'frame_seq', None), code))
        elif frame.type == TYPE_HEARTBEAT:
            self._heartbeat(frame, now)
        elif frame.type in (TYPE_HEALTH, TYPE_PROBE):
            self._data(frame, now)
        elif frame.type == TYPE_ERROR:
            self._fail(PATH_FAULT + ':INGEST_ERROR', bytes(frame.payload[:80]).decode(errors='replace'))
        else:
            self._fail(PATH_FAULT + ':FRAME_INVALID', 'type=%s' % frame.type)

    def _heartbeat(self, frame, now: int):
        """생존 신호: 송신부의 버림 수와 그래프. 버림은 조용히 넘기지 않고 래치한다."""
        try:
            dropped, graph = self.decode_heartbeat(frame)
        except self.frame_error as exc:
            self._invalid(str(exc)[:80])
            return
        if dropped:                                        # 대기열이 넘쳐 증거를 버렸다 = 흐름이 온전하지 않다
            self._fail(PATH_FAULT + ':INGEST_ERROR', 'QUEUE_OVERFLOW dropped=%d' % dropped)
            return
        why = self.binding.update_graph(graph, now)
        if why or self.binding.latched:
            self._fail(why or self.binding.latched, 'graph')
            return
        self.frames['heartbeat'] += 1
        self.last_heartbeat_rx_ns = frame.rx_mono_ns
        if self.first_heartbeat_ns is None:                # 시작 시한을 정하기 위한 측정값
            self.first_heartbeat_ns = now
            self.event('clock_channel_first_heartbeat', since_open_ms=round((now - self.opened_ns) / 1e6, 3),
                       rx_since_open_ms=round((frame.rx_mono_ns - self.opened_ns) / 1e6, 3))

    def _data(self, frame, now: int):
        """상태 보고·프로브 응답 하나. 결속이 수락 → 감시기가 수락 → 그때만 결속 확정(commit)."""
        kind = 'health' if frame.type == TYPE_HEALTH else 'probe'
        gid, payload = bytes(frame.writer_gid), bytes(frame.payload)
        if len(gid) != GID_BYTES or not any(gid) or len(payload) > PAYLOAD_MAX:     # 해석기가 이미 거르는 것의 방어 확인
            self._invalid(kind)
            return
        self.frames[kind] += 1
        try:
            text = payload.decode('utf-8')
            msg = json.loads(text)
        except ValueError:                                 # 내용이 깨진 메시지는 버린다(발행자의 내용은 흐름 장애가 아니다)
            msg = None
        if not isinstance(msg, dict):
            self.monitor.note_reject('%s_BAD_JSON' % kind.upper())
            return
        before = self.monitor.monitor.latched_fault
        if kind == 'probe' and self._other_central(msg):
            # 인계 v3 §3의 순서: 서명이 맞아도 **이번 Central 실행**의 요청에 대한 응답이 아니면 결속 검사에 넘기지 않는다.
            # 거부만 하고 래치하지 않는다(재시작 직후의 옛 응답이 새 결속을 닫지 않게).
            self.monitor.note_reject('PROBE_SESSION_MISMATCH')
            self._record(kind, frame, msg, now, False, 'PROBE_SESSION_MISMATCH', before)
            return
        check = self.binding.check_health if kind == 'health' else self.binding.check_probe
        decision = check(msg, gid, now)
        accepted = False
        if self.binding.latched:
            reason = self.binding.latched
            self._fail(reason, 'binding %s' % kind)          # 먼저 닫고 기록한다
            self._record(kind, frame, msg, now, False, reason, before)
            return
        if not decision.accept:                            # 이번 증거만 버린다. 저장하지 않는다
            self.monitor.note_reject(decision.reason or '%s_NOT_BOUND' % kind.upper())
        elif kind == 'health':
            accepted = self.monitor.on_edge_health(text, frame.rx_mono_ns)
            if accepted and self.monitor.monitor.latched_fault is None:
                self.binding.commit_health(msg, gid)
        else:
            accepted = self.monitor.on_probe_reply(text, frame.rx_mono_ns, frame.rx_wall_ns)
            if accepted and self.monitor.monitor.latched_fault is None:
                self.binding.commit_probe(msg, gid)
        if self.binding.latched:
            self._fail(self.binding.latched, 'commit %s' % kind)
        self._record(kind, frame, msg, now, accepted, None if decision.accept else decision.reason, before)

    def _other_central(self, msg) -> bool:
        """서명이 맞는 응답인데 현재 Central 세션의 것이 아닌가. 서명이 틀리면 여기서 판단하지 않는다(결속이 인증 실패로 처리)."""
        try:
            signed = verify_clock_health_hmac(msg, self.monitor.key)
        except (TypeError, ValueError, RecursionError):
            return False
        return signed and msg.get('central_session_id') != self.monitor.session_id

    def _check_alive(self):
        """결속의 생존 확인을 매 주기 부른다. 첫 생존 신호 전에는 시한이 없고(결속도 None) 기다린 시간만 남긴다."""
        now = self.clock_ns()
        why = self.binding.check_alive(now)
        if why or self.binding.latched:
            self._fail(why or self.binding.latched, 'heartbeat')
            return
        if self.first_heartbeat_ns is None:
            if now >= self.next_wait_report_ns:
                self.next_wait_report_ns = now + WAIT_REPORT_NS
                self.event('clock_channel_waiting', since_open_ms=round((now - self.opened_ns) / 1e6, 1), frames=dict(self.frames))
            return
        if now - self.last_heartbeat_rx_ns > self.heartbeat_timeout_ns:      # 연결부도 수신 시각 기준으로 한 번 더 확인한다
            self._fail(PATH_FAULT + ':HEARTBEAT_TIMEOUT', 'heartbeat_age_ms=%.1f' % ((now - self.last_heartbeat_rx_ns) / 1e6))

    # ---- 장애 ----
    def _fail(self, reason: str, detail: str = ''):
        if self.latched is not None:
            return
        self.latched = str(reason)
        discard = self.latched.startswith(PATH_FAULT)      # 경로 장애는 옛 증거까지 버린다. 신원 불일치는 추정을 보존한다
        fault_ns = self.clock_ns()
        try:
            self.on_fault(self.latched, discard)           # 닫기와 철회가 먼저다. 기록이 늦거나 막혀도 안전 조치가 밀리지 않는다
        finally:
            self.event('clock_channel_fault', reason=self.latched, detail=detail, discard=discard, fault_mono_ns=fault_ns)

    # ---- 상태·계측 ----
    def snapshot(self) -> Dict[str, Any]:
        return {'latched': self.latched, 'frames': dict(self.frames),
                'first_heartbeat_ms': None if self.first_heartbeat_ns is None
                else round((self.first_heartbeat_ns - self.opened_ns) / 1e6, 3)}

    def _record(self, kind, frame, msg, now, accepted, bind_reason, latched_before):
        """[계측] D5_CLOCK_TRACE=1일 때만. 기존 분석기의 사건 이름을 유지한다. 키·서명 값은 기록하지 않는다.

        enter_mono[s] = 수신부 콜백 진입(전달 + 실행기 대기가 끝난 시각, 이전 의미와 같은 자리), proc_mono[s] = central_net 처리 시각.
        """
        if not self.trace:
            return
        enter, proc = frame.rx_mono_ns / 1e9, now / 1e9
        handler_ms = round((self.clock_ns() - now) / 1e6, 3)
        if kind == 'health':
            sid = str(msg.get('session_id'))[:8]            # 세션 ID는 무작위 식별자(비밀 아님). 앞 8자만
            if sid not in self._seen_sessions and len(self._seen_sessions) < 16:
                self._seen_sessions.add(sid)
                self.event('trace_health_first', session=sid)
            sample = self.monitor.monitor.edge_sample
            self.event('trace_health_rx', session=sid, seq=msg.get('seq'), enter_mono=enter, proc_mono=proc, handler_ms=handler_ms,
                       taken=bool(sample and str(sample.session_id)[:8] == sid and sample.seq == msg.get('seq')),
                       accepted=accepted, bind_reason=bind_reason)
        else:
            seq = msg.get('seq')
            if type(seq) is int:
                if seq in self._seen_probe_seqs:            # 한 요청에 두 번째 응답 = 응답자가 둘
                    self.event('trace_probe_second_reply', seq=seq)
                self._seen_probe_seqs.add(seq)
            self.event('trace_probe_rx', seq=seq, t2_mono_ns=msg.get('t2_e_mono_ns'), enter_mono=enter, proc_mono=proc,
                       handler_ms=handler_ms, accepted=accepted, reject=[] if accepted else [bind_reason or 'MONITOR_REJECTED'])
        if self.monitor.monitor.latched_fault != latched_before:
            self.event('trace_monitor_latch', reason=self.monitor.monitor.latched_fault, via=kind)


def build(fd: int, key: bytes, robot_id: str, monitor, event, on_fault, trace: bool = False) -> ClockChannel:
    """실제 실행 구성. 프레임 해석·결속 모듈이 없으면 ImportError(central_net은 시작하지 않는다)."""
    import clock_binding                                    # 인계 v3 §4의 모듈(별도 담당)
    import clock_ingest_wire
    binding = clock_binding.ClockBinding(key, robot_id, **CANDIDATE_LIMITS)
    return ClockChannel(adopt_socket(fd), clock_ingest_wire.FrameDecoder(), binding, monitor, clock_ingest_wire.FrameError,
                        clock_ingest_wire.decode_heartbeat, event, on_fault, trace=trace)
