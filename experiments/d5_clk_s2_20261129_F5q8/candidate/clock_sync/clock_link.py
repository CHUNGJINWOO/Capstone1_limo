"""P0-3 시계 감시(sync_monitor.py·chrony_parser.py, 수정 없음)를 실제 D5 프로세스에 붙이는 연결부.

구성(누가 무엇을 하나)
  LIMO   edge_clock_reporter  : 자기 chrony 상태를 서명해 보내고(/edge/clock_health), Central의 프로브에 답한다.
  Central central_net          : ClockMonitorThread(감시기 계산)와 ClockGate(소비 측 만료 감시)를 갖는다. 시계 근거가 없으면 센서 세션을 열지 않고
                                  명령 권한을 거둔다.
  Central central_local        : ClockGate를 **하나 더** 둔다. central_net이 죽거나 멈추면 스스로 만료를 보고 게이트와 D3 세션을 닫는다.
왜 감시기를 별도 스레드로 두나: 계산이 멈춰도(hang) 소비 쪽은 계속 돌며 '새 상태가 안 온다'를 단조 시계로 알 수 있어야 한다.
원칙: header.stamp를 고치지 않는다. 20 ms 예산은 sync_monitor.CLOCK_LIMIT_NS 그대로다(설정으로 늘리는 경로 없음).
      키·HMAC 값은 어떤 로그에도 쓰지 않는다.
단위: *_ns [ns], *_s [s].
"""
from __future__ import annotations

import json
import os
import secrets
import stat
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from chrony_parser import ChronyParseError, parse_chronyc_csv, query_chronyc_tracking
from sync_monitor import IndependentSyncWatchdog, SyncConfig, sign_clock_health, verify_clock_health_hmac
from filters import MONITORS, read_adj

HEALTH_PERIOD_S = 0.5          # 상태 보고·프로브 주기(sync_monitor의 만료 2.0 s 안에 3회 이상)
EVAL_PERIOD_S = 0.1            # 감시기 평가·상태 하트비트 주기
CONSUMER_MAX_AGE_S = 1.0       # 소비 측이 상태 하트비트를 기다리는 한도(P0-3 제안 값)
CHRONY_TIMEOUT_S = 0.4         # chronyc 응답 한도
KEY_MIN_BYTES = 32


def load_key(path: str) -> bytes:
    """HMAC 키 파일을 읽는다. 본인 소유의 일반 파일이고 그룹·타인 권한이 없어야 한다(0600/0400). 아니면 시작을 거부한다."""
    st = os.lstat(path)
    if not stat.S_ISREG(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise ValueError('CLOCK_KEY_FILE_UNSAFE (일반 파일·본인 소유·0600 필요)')
    with open(path, 'rb') as f:
        key = f.read(4096)
    if len(key) < KEY_MIN_BYTES:
        raise ValueError('CLOCK_KEY_TOO_SHORT')
    return key


def read_boot_id() -> str:
    with open('/proc/sys/kernel/random/boot_id') as f:
        return f.read().strip()


class ChronySource:
    """chrony 상태 한 번 읽기. 'chronyc'(실제, 읽기 전용 질의) 또는 'synthetic:<json 파일>'(시험 전용).

    synthetic 파일(없는 키는 정상값): stratum, leap, ref_id, ref_ip, system_time_s, root_delay_s, root_disp_s, ref_age_s,
    wall_bias_ns(보고·프로브의 벽시각에 더함 — 시스템 시계는 바꾸지 않는다), unresponsive(true면 오류), hang(true면 응답 없음).
    """

    def __init__(self, spec: str, allow_synthetic: bool = False):
        if spec == 'chronyc':
            self.path = None
        elif spec.startswith('synthetic:'):
            if not allow_synthetic:
                raise ValueError('SYNTHETIC_CLOCK_NOT_ALLOWED (--allow-synthetic-clock 없이 합성 시계 사용 불가)')
            self.path = spec.split(':', 1)[1]
        else:
            raise ValueError('UNKNOWN_CHRONY_SOURCE')
        self.synthetic = self.path is not None
        self.raw_bias_ns = 0            # 시험: raw(하드웨어) 시계에만 더하는 편향 — 조정으로 보이지 않는 drift·불연속 모사

    def _control(self) -> Dict[str, Any]:
        try:
            with open(self.path) as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {'unresponsive': True}
        except (OSError, ValueError):
            return {'unresponsive': True}                     # 제어 파일이 사라지거나 깨지면 '응답 없음'

    def sample(self) -> Tuple[str, int]:
        """(chronyc -c tracking 형식 한 줄, 벽시각 편향 ns). 실패하면 ChronyParseError."""
        if not self.synthetic:
            t = query_chronyc_tracking(CHRONY_TIMEOUT_S)      # 파싱까지 통과해야 한다
            sign = lambda ns: '%.9f' % (ns / 1e9)
            line = ','.join([t.reference_id, t.reference_name, str(t.stratum), '%.6f' % t.ref_time_epoch_s, sign(t.system_time_ns),
                             sign(t.last_offset_ns), sign(t.rms_offset_ns), '%.3f' % t.frequency_ppm, '%.3f' % t.residual_freq_ppm,
                             '%.3f' % t.skew_ppm, sign(t.root_delay_ns), sign(t.root_dispersion_ns), '%.1f' % t.update_interval_s,
                             t.leap_status])
            return line, 0
        c = self._control()
        while c.get('hang'):                                   # 시험: chronyd가 응답하지 않음(호출 스레드가 멈춤)
            time.sleep(0.05)
            c = self._control()
        if c.get('unresponsive'):
            raise ChronyParseError('CHRONYC_EXEC_FAILED:synthetic')
        bias = int(c.get('wall_bias_ns', 0))
        self.raw_bias_ns = int(c.get('raw_bias_ns', 0))
        ref_time = (time.time_ns() + bias) / 1e9 - float(c.get('ref_age_s', 1.0))
        line = '%s,%s,%d,%.6f,%.9f,+0.000000000,0.000050000,0.000,+0.000,0.100,%.9f,%.9f,8.0,%s' % (
            c.get('ref_id', '7F7F0101'), c.get('ref_ip', ''), int(c.get('stratum', 10)), ref_time, float(c.get('system_time_s', 0.0)),
            float(c.get('root_delay_s', 0.001)), float(c.get('root_disp_s', 0.0003)), c.get('leap', 'Normal'))
        parse_chronyc_csv(line)
        return line, bias


class ChronyPoller(threading.Thread):
    """chrony 질의를 별도 스레드에서 주기 실행한다. 질의가 멈춰도 ROS executor와 감시기 평가는 계속 돈다."""

    def __init__(self, source: ChronySource, on_sample: Callable[[str, int], None], on_error: Callable[[str], None]):
        super().__init__(daemon=True)
        self.source, self.on_sample, self.on_error = source, on_sample, on_error
        self.stop_event = threading.Event()

    def run(self):
        while not self.stop_event.is_set():
            try:
                line, bias = self.source.sample()
                self.on_sample(line, bias)
            except (ChronyParseError, ValueError) as exc:
                self.on_error(str(exc)[:80])
            self.stop_event.wait(HEALTH_PERIOD_S)


def health_message(role: str, robot_id: str, boot_id: str, session_id: str, seq: int, line: str, bias_ns: int, key: bytes,
                   declared: Optional[Dict[str, str]] = None) -> str:
    """declared(SP1): Edge의 자기 선언 {edge_profile, edge_chrony}. 같은 HMAC으로 서명되므로 키 없이 바꿀 수 없다."""
    body = {
        'role': role, 'robot_id': robot_id, 'sender_id': role + '_clock', 'boot_id': boot_id, 'session_id': session_id, 'seq': seq,
        'wall_ns': time.time_ns() + bias_ns, 'mono_ns': time.monotonic_ns(), 'boottime_ns': time.clock_gettime_ns(time.CLOCK_BOOTTIME),
        'chrony_csv': line}
    body.update(declared or {})
    return json.dumps(sign_clock_health(body, key))


def probe_reply(request: str, robot_id: str, boot_id: str, bias_ns: int, key: bytes, t2_mono_ns: int, t2_wall_ns: int,
                t2_raw_ns: Optional[int] = None, raw_bias_ns: int = 0) -> Optional[str]:
    """Edge: 인증된 자기 로봇 대상 프로브에만 답한다. t2는 수신 시각. raw(CLOCK_MONOTONIC_RAW)는 후보 C의 조정량 계산용."""
    try:
        d = json.loads(request)
    except ValueError:
        return None
    if not isinstance(d, dict) or d.get('robot_id') != robot_id or not verify_clock_health_hmac(d, key):
        return None
    body = {'robot_id': robot_id, 'central_session_id': d.get('central_session_id'), 'seq': d.get('seq'), 'probe_nonce': d.get('probe_nonce'),
            'boot_id': boot_id, 't2_e_wall_ns': t2_wall_ns + bias_ns, 't2_e_mono_ns': t2_mono_ns}
    t3 = read_adj()
    if t2_raw_ns is not None and t3 is not None:
        body.update(t2_e_raw_ns=t2_raw_ns + raw_bias_ns, t3_e_wall_ns=t3[0] + bias_ns, t3_e_raw_ns=t3[1] + raw_bias_ns)
    else:
        body.update(t3_e_wall_ns=time.time_ns() + bias_ns)
    body['t3_e_mono_ns'] = time.monotonic_ns()
    return json.dumps(sign_clock_health(body, key))


class ClockMonitorThread(threading.Thread):
    """Central: SyncMonitor를 한 스레드에서만 다룬다(잠금으로 ROS 콜백과 직렬화). 결과는 latest()·probes()로 가져간다."""

    def __init__(self, robot_id: str, key: bytes, source: ChronySource, central_ip: Optional[str] = None, hang_file: str = '',
                 clock_filter: str = 'latest'):
        super().__init__(daemon=True)
        self.robot_id, self.key, self.hang_file = robot_id, key, hang_file
        self.filter, self.source = clock_filter, source
        self.session_id = secrets.token_hex(8)
        self.boot_id = read_boot_id()
        extra = {'central_adj_fn': self._central_adj} if clock_filter.startswith('interval') else {}
        self.monitor = MONITORS[clock_filter](SyncConfig(robot_id=robot_id, central_session_id=self.session_id, central_ip=central_ip), key,
                                              **extra)
        self.lock = threading.Lock()
        self.seq = 0
        self._status: Optional[Dict[str, Any]] = None
        self._next_probe = 0.0
        self.last_reject: Dict[str, int] = {}
        self.declared: Optional[Dict[str, Any]] = None      # SP1: 감시기가 받아들인 Edge 보고의 자기 선언
        self.bias_ns = 0
        self.stop_event = threading.Event()
        self.poller = ChronyPoller(source, self._central_sample, self._central_error)

    def _central_adj(self) -> Optional[int]:
        pair = read_adj()
        return None if pair is None else (pair[0] + self.bias_ns) - (pair[1] + self.source.raw_bias_ns)

    # ---- chrony(자기 호스트) ----
    def _central_sample(self, line: str, bias_ns: int):
        with self.lock:
            self.seq += 1
            self.bias_ns = bias_ns
            msg = json.loads(health_message('central', self.robot_id, self.boot_id, self.session_id, self.seq, line, bias_ns, self.key))
            self._note(self.monitor.update_central(msg, time.monotonic_ns()))

    def _central_error(self, why: str):
        with self.lock:
            self.monitor.report_central_chrony_error(why, time.monotonic_ns())

    # ---- Edge에서 온 것(ROS 콜백이 호출) ----
    def on_edge_health(self, data: str):
        def apply(d):
            now = time.monotonic_ns()
            why = self.monitor.update_edge_health(d, now)
            s = self.monitor.edge_sample
            # 감시기가 HMAC·순번을 통과시켜 '현재 표본'으로 삼은 바로 그 메시지의 선언만 기록한다(위조·재생은 반영 안 됨).
            if s is not None and s.session_id == d.get('session_id') and s.seq == d.get('seq') and s.rx_mono_ns == now:
                self.declared = {'edge_profile': str(d.get('edge_profile'))[:40], 'edge_chrony': str(d.get('edge_chrony'))[:20],
                                 'session_id': str(d.get('session_id'))[:40], 'rx_mono_ns': now}
            return why
        self._edge(data, apply)

    def declared_snapshot(self, now_mono_ns: int) -> Optional[Dict[str, Any]]:
        with self.lock:
            if self.declared is None:
                return None
            d = dict(self.declared)
        rx = d.pop('rx_mono_ns')
        d.update(central_chrony='synthetic' if self.source.synthetic else 'chronyc', filter=self.filter,
                 age_s=round((now_mono_ns - rx) * 1e-9, 3))
        return d

    def on_probe_reply(self, data: str):
        rx_mono, rx_wall = time.monotonic_ns(), time.time_ns()       # 수신 시각은 잠금 대기 전에 찍는다
        self._edge(data, lambda d: self.monitor.on_probe_reply(d, rx_mono, rx_wall + self.bias_ns))

    def _edge(self, data: str, apply):
        if len(data) > 4000:
            return
        try:
            d = json.loads(data)
        except ValueError:
            return
        if isinstance(d, dict):
            with self.lock:
                self._note(apply(d))

    def _note(self, why: Optional[str]):
        if why:
            self.last_reject[why] = self.last_reject.get(why, 0) + 1

    # ---- 평가 ----
    def run(self):
        self.poller.start()
        while not self.stop_event.is_set():
            if self.hang_file and os.path.exists(self.hang_file):        # 시험: 감시기 계산이 멈춤(프로세스는 살아 있음)
                time.sleep(3600)
            with self.lock:
                st = self.monitor.emit_status_heartbeat(time.monotonic_ns())
                dec = self.monitor.evaluate(time.monotonic_ns())
                lo, hi, n = getattr(self.monitor, 'last_bounds', (None, None, 0))
                st.update(probe_rtt_ns=dec.probe_rtt_ns, drift_budget_ns=dec.drift_budget_ns, monitor_session=self.session_id,
                          filter=self.filter, bound_lo_ns=lo, bound_hi_ns=hi, bound_samples=n,
                          probe_seq=getattr(self.monitor.last_probe, 'seq', None))
                self._status = st
            self.stop_event.wait(EVAL_PERIOD_S)

    def latest(self) -> Optional[Dict[str, Any]]:
        with self.lock:
            return None if self._status is None else dict(self._status)

    def due_probe(self) -> Optional[str]:
        """보낼 때가 됐으면 **지금** 시각을 찍은 프로브를 만든다. 호출자는 바로 발행해야 한다(찍고 늦게 보내면 왕복 시간과 오차 상한이 부푼다)."""
        now = time.monotonic()
        with self.lock:
            if now < self._next_probe:
                return None
            self._next_probe = now + HEALTH_PERIOD_S
            return json.dumps(self.monitor.issue_probe(time.monotonic_ns(), time.time_ns() + self.bias_ns))

    def rejects(self) -> Dict[str, int]:
        with self.lock:
            return dict(self.last_reject)

    def close(self):
        self.stop_event.set()
        self.poller.stop_event.set()


class ClockGate:
    """소비 측 판정: IndependentSyncWatchdog + 상태 전이 기록. 한 번 정상이 된 뒤의 실패는 프로세스가 재시작할 때까지 래치된다."""

    def __init__(self, max_age_s: float = CONSUMER_MAX_AGE_S):
        self.watchdog = IndependentSyncWatchdog(max_monitor_age_s=max_age_s)
        self.ok = False
        self.reason = 'SYNC_MONITOR_MISSING'
        self.status: Optional[Dict[str, Any]] = None

    def feed(self, status: Any, now_mono_ns: int):
        if isinstance(status, dict) and type(status.get('seq')) is int:
            before = self.watchdog.last_seq
            self.watchdog.on_monitor_status(status, now_mono_ns)
            if self.watchdog.last_seq != before:
                self.status = status

    def check(self, now_mono_ns: int) -> Optional[Tuple[bool, str]]:
        """전이가 있으면 (ok, reason), 없으면 None."""
        ok, reason = self.watchdog.check(now_mono_ns)
        changed = ok != self.ok or reason != self.reason
        self.ok, self.reason = ok, reason
        return (ok, reason) if changed else None

    @property
    def latched(self) -> Optional[str]:
        return self.watchdog.latched_reason

    def offsets(self) -> Tuple[Optional[int], Optional[int]]:
        if not self.ok or self.status is None:
            return None, None
        return self.status.get('offset_ns'), self.status.get('uncertainty_ns')
