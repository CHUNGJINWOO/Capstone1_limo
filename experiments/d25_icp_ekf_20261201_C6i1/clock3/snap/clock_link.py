"""P0-3 시계 감시(sync_monitor.py·chrony_parser.py, 수정 없음)를 실제 D5 프로세스에 붙이는 연결부.

구성(누가 무엇을 하나)
  LIMO   edge_clock_reporter  : 자기 chrony 상태를 서명해 보내고(/edge/clock_health), Central의 프로브에 답한다.
  Central central_net          : ClockMonitorThread(감시기 계산)와 ClockGate(소비 측 만료 감시)를 갖는다. 시계 근거가 없으면 센서 세션을 열지 않고
                                  명령 권한을 거둔다.
  Central central_local        : ClockGate를 **하나 더** 둔다. central_net이 죽거나 멈추면 스스로 만료를 보고 게이트와 D3 세션을 닫는다.
왜 감시기를 별도 스레드로 두나: 계산이 멈춰도(hang) 소비 쪽은 계속 돌며 '새 상태가 안 온다'를 단조 시계로 알 수 있어야 한다.
원칙: header.stamp를 고치지 않는다. 20 ms 예산은 sync_monitor.CLOCK_LIMIT_NS 그대로다(설정으로 늘리는 경로 없음).
      키·HMAC 값은 어떤 로그에도 쓰지 않는다.
4C(증거 결속): Edge 증거의 흐름은 LIMO 보고기 → C++ 수신부(clock_ingest) → 상속 소켓 → central_net의 clock_channel → ClockBinding →
      여기의 감시기다. 감시기에 넘기는 **수신 시각은 C++ 수신부가 콜백 첫 줄에서 읽은 CLOCK_MONOTONIC·CLOCK_REALTIME 값**이다.
      Python에서 처리한 시각으로 바꾸면 파이프에서 지난 시간만큼 증거가 새것으로 보여 만료(2.0 s)와 프로브 계산이 느슨해지므로 금지한다.
      그래서 아래 두 입력 함수는 수신 시각을 **반드시** 인자로 받는다(기본값 없음).
단위: *_ns [ns], *_s [s].
"""
from __future__ import annotations

import json
import os
import re
import secrets
import stat
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from chrony_parser import ChronyParseError, parse_chronyc_csv, query_chronyc_tracking
from clock_reprove import ReprovingWatchdog
from sync_monitor import IndependentSyncWatchdog, SyncConfig, sign_clock_health, verify_clock_health_hmac
from filters import MONITORS, read_adj

HEALTH_PERIOD_S = 0.5          # 상태 보고·프로브 주기(sync_monitor의 만료 2.0 s 안에 3회 이상)
EVAL_PERIOD_S = 0.1            # 감시기 평가·상태 하트비트 주기
CONSUMER_MAX_AGE_S = 1.0       # 소비 측이 상태 하트비트를 기다리는 한도(P0-3 제안 값)
CHRONY_TIMEOUT_S = 0.4         # chronyc 응답 한도
KEY_MIN_BYTES = 32
EDGE_SESSION_RE = re.compile(r'[0-9a-f]{16}\Z')   # 보고기 실행 식별자: token_hex(8). 비밀이 아니라 '어느 실행인가'의 표시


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


def _require_ns(value):
    """수신 시각은 0보다 큰 정수[ns]여야 한다. 빠뜨렸거나 초 단위 실수를 넘기는 연결 실수를 바로 드러낸다."""
    if type(value) is not int or value <= 0:
        raise TypeError('RX_TIME_REQUIRED_NS')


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
                t2_raw_ns: Optional[int] = None, raw_bias_ns: int = 0, *, session_id: str) -> Optional[str]:
    """Edge: 인증된 자기 로봇 대상 프로브에만 답한다. t2는 수신 시각. raw(CLOCK_MONOTONIC_RAW)는 후보 C의 조정량 계산용.

    session_id(필수, 4C): 상태 보고에 쓰는 것과 같은 이 보고기 실행의 식별자. HMAC 서명 **대상 본문**에 들어가므로 키 없이 바꿀 수 없다.
    왜: 응답에 세션이 없으면 상태를 한 번도 보내지 않은 응답자의 시각이 오차 계산에 들어갈 수 있었다(T0에서 +5 ms 편향이 반영됨).
    Central은 상태 보고로 고정한 세션과 다르면 거부·래치한다. 서명과 세션 일치는 필요조건이며 발행자 인증을 대신하지 않는다.
    """
    if not isinstance(session_id, str) or not EDGE_SESSION_RE.match(session_id):
        raise ValueError('BAD_EDGE_SESSION_ID')
    try:
        d = json.loads(request)
    except ValueError:
        return None
    if not isinstance(d, dict) or d.get('robot_id') != robot_id or not verify_clock_health_hmac(d, key):
        return None
    body = {'robot_id': robot_id, 'central_session_id': d.get('central_session_id'), 'seq': d.get('seq'), 'probe_nonce': d.get('probe_nonce'),
            'boot_id': boot_id, 'session_id': session_id, 't2_e_wall_ns': t2_wall_ns + bias_ns, 't2_e_mono_ns': t2_mono_ns}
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
                 clock_filter: str = 'latest', shadow_filter: str = ''):
        super().__init__(daemon=True)
        self.robot_id, self.key, self.hang_file = robot_id, key, hang_file
        self.filter, self.source = clock_filter, source
        self.session_id = secrets.token_hex(8)
        self.boot_id = read_boot_id()
        extra = {'central_adj_fn': self._central_adj} if clock_filter.startswith('interval') else {}
        self.monitor = MONITORS[clock_filter](SyncConfig(robot_id=robot_id, central_session_id=self.session_id, central_ip=central_ip), key,
                                              **extra)
        # [12-01] 그림자 감시기: 같은 증거를 별도 객체에 넣어 결과만 상태에 싣는다. 판정·래치·권한에는 쓰지 않는다. 오류는 삼키고 센다.
        self.shadow, self.shadow_filter, self.shadow_errors, self.shadow_latches = None, shadow_filter, 0, 0
        if shadow_filter:
            sx = {'central_adj_fn': self._central_adj} if shadow_filter.startswith('interval') else {}
            self.shadow = MONITORS[shadow_filter](SyncConfig(robot_id=robot_id, central_session_id=self.session_id, central_ip=central_ip), key, **sx)
        self.lock = threading.Lock()
        self.seq = 0
        self._status: Optional[Dict[str, Any]] = None
        self._next_probe = 0.0
        self.last_reject: Dict[str, int] = {}
        self.declared: Optional[Dict[str, Any]] = None      # SP1: 감시기가 받아들인 Edge 보고의 자기 선언
        self.bias_ns = 0
        self.fault: Optional[str] = None                    # 4C: 증거 경로·발행자 결속의 첫 래치 사유. 프로세스 재시작 전에는 풀지 않는다
        self.evidence_discarded = False
        self.stop_event = threading.Event()
        self.poller = ChronyPoller(source, self._central_sample, self._central_error)

    def _shadow(self, fn):
        """(잠금 안) 그림자 감시기 호출. 어떤 예외도 주 판정으로 나가지 않는다."""
        if self.shadow is None:
            return
        try:
            fn(self.shadow)
        except Exception:
            self.shadow_errors += 1

    def _central_adj(self) -> Optional[int]:
        pair = read_adj()
        return None if pair is None else (pair[0] + self.bias_ns) - (pair[1] + self.source.raw_bias_ns)

    # ---- chrony(자기 호스트) ----
    def _central_sample(self, line: str, bias_ns: int):
        with self.lock:
            self.seq += 1
            self.bias_ns = bias_ns
            msg = json.loads(health_message('central', self.robot_id, self.boot_id, self.session_id, self.seq, line, bias_ns, self.key))
            t = time.monotonic_ns()
            self._note(self.monitor.update_central(msg, t))
            self._shadow(lambda m: m.update_central(json.loads(json.dumps(msg)), t))

    def _central_error(self, why: str):
        with self.lock:
            self.monitor.report_central_chrony_error(why, time.monotonic_ns())
            self._shadow(lambda m: m.report_central_chrony_error(why, time.monotonic_ns()))

    # ---- Edge에서 온 것(C++ 수신부의 프레임을 확인한 clock_channel이 호출) ----
    def on_edge_health(self, data: str, rx_mono_ns: int) -> bool:
        """상태 보고 하나를 감시기에 넣는다. 반환값은 감시기가 **이번 메시지를** 현재 Edge 표본으로 삼았는지다(결속 확정의 전제).

        rx_mono_ns: C++ 수신부 콜백 첫 줄의 CLOCK_MONOTONIC[ns]. 상태의 나이와 만료는 이 시각부터 잰다.
        """
        _require_ns(rx_mono_ns)
        taken = []

        def apply(d):
            before = self.monitor.edge_sample
            self._shadow(lambda m: m.update_edge_health(dict(d), rx_mono_ns))
            why = self.monitor.update_edge_health(d, rx_mono_ns)
            s = self.monitor.edge_sample
            # 감시기가 HMAC·순번을 통과시켜 '현재 표본'으로 새로 삼은 바로 그 메시지의 선언만 기록한다(위조·재생은 반영 안 됨).
            if s is not None and s is not before and s.session_id == d.get('session_id') and s.seq == d.get('seq'):
                self.declared = {'edge_profile': str(d.get('edge_profile'))[:40], 'edge_chrony': str(d.get('edge_chrony'))[:20],
                                 'session_id': str(d.get('session_id'))[:40], 'rx_mono_ns': rx_mono_ns}
                taken.append(True)
            return why
        self._edge(data, apply)
        return bool(taken)

    def declared_snapshot(self, now_mono_ns: int) -> Optional[Dict[str, Any]]:
        with self.lock:
            if self.declared is None:
                return None
            d = dict(self.declared)
        rx = d.pop('rx_mono_ns')
        d.update(central_chrony='synthetic' if self.source.synthetic else 'chronyc', filter=self.filter,
                 age_s=round((now_mono_ns - rx) * 1e-9, 3))
        return d

    def on_probe_reply(self, data: str, rx_mono_ns: int, rx_wall_ns: int) -> bool:
        """프로브 응답 하나를 감시기에 넣는다. 반환값은 감시기가 이 응답을 현재 프로브로 삼았는지다.

        t4(Central 수신 시각)는 C++ 수신부가 읽은 두 시계값이다. 벽시각에는 시험용 합성 편향(bias_ns)만 더한다(실제 chrony에서는 0).
        """
        _require_ns(rx_mono_ns)
        _require_ns(rx_wall_ns)
        taken = []

        def apply(d):
            before = self.monitor.last_probe
            self._shadow(lambda m: m.on_probe_reply(dict(d), rx_mono_ns, rx_wall_ns + self.bias_ns))
            why = self.monitor.on_probe_reply(d, rx_mono_ns, rx_wall_ns + self.bias_ns)
            if why is None and self.monitor.last_probe is not before:
                taken.append(True)
            return why
        self._edge(data, apply)
        return bool(taken)

    def _edge(self, data: str, apply):
        if len(data) > 4000 or self.fault is not None:      # 래치 뒤의 증거는 감시기에 넣지 않는다(소급·자동 회복 없음)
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

    def note_reject(self, why: str):
        """감시기에 넣기 전에(결속 검사에서) 버린 증거의 사유를 같은 계수표에 남긴다."""
        with self.lock:
            self._note(why)

    # ---- 4C: 증거 경로·결속의 장애 ----
    def fail_path(self, reason: str, discard_evidence: bool) -> str:
        """감시 결과를 영구히 실패로 만든다. 돌려주는 값은 **처음** 걸린 사유다(감시기가 먼저 래치했으면 그 사유).

        discard_evidence=True(수신부 종료·정지·프레임 위반 등 경로 장애): 지금까지의 Edge 표본·프로브·대기 중인 요청·선언을 버린다.
          수신부가 다시 떠도 옛 증거를 이어 쓸 수 없다(재시작은 central_net까지 새 프로세스).
        discard_evidence=False(발행자·세션 불일치): 감시기의 추정은 그대로 둔다(공격 응답이 추정을 바꾸지 않았음을 확인할 수 있게).
          두 경우 모두 상태는 ok=False이고 새 증거를 받지 않는다. 장애가 사라져도 풀리지 않으며 자동 재승인·자동 주행은 없다.
        sync_monitor.py·filters.py는 바꾸지 않고 그 객체의 상태만 이 연결부에서 다룬다.
        """
        with self.lock:
            if self.fault is None:
                self.fault = self.monitor.latched_fault or reason
            if discard_evidence:
                self.evidence_discarded = True
                self.monitor.edge_sample = None
                self.monitor.last_probe = None
                self.monitor.pending_probes.clear()
                self.declared = None
                self._shadow(lambda m: m.reset_generation())      # [Claude-06] 버린 증거를 그림자도 버린다
            if self._status is not None:
                self._apply_fault(self._status)
            return self.fault

    def _apply_fault(self, st: Dict[str, Any]):
        """(잠금 안) 발행하는 상태를 래치에 맞춘다. 버린 증거에서 나온 수치는 남기지 않는다."""
        if self.fault is None:
            return
        st.update(ok=False, reason=self.fault, latched_fault=self.fault)
        if self.evidence_discarded:
            st.update(offset_ns=None, uncertainty_ns=None, worst_abs_error_ns=None, probe_rtt_ns=None, bound_lo_ns=None,
                      bound_hi_ns=None, bound_samples=0, probe_seq=None, chrony_worst_ns=None, probe_age_ns=None)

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
                          probe_seq=getattr(self.monitor.last_probe, 'seq', None),
                          probe_age_ns=None if self.monitor.last_probe is None
                          else st['issued_mono_ns'] - self.monitor.last_probe.t4_c_mono_ns)
                self._apply_fault(st)
                if self.shadow is not None:
                    def put(m):
                        d2 = m.evaluate(time.monotonic_ns())
                        lo2, hi2, n2 = getattr(m, 'last_bounds', (None, None, 0))
                        st['shadow'] = {'filter': self.shadow_filter, 'ok': d2.ok, 'reason': d2.reason, 'worst_abs_error_ns': d2.worst_abs_error_ns,
                                        'bound_lo_ns': lo2, 'bound_hi_ns': hi2, 'bound_samples': n2, 'latched': m.latched_fault,
                                        'errors': self.shadow_errors, 'latch_count': self.shadow_latches, 'authority_effect': 'NONE'}
                        if m.latched_fault:          # [Claude-06 검토] 그림자는 래치를 세고 새 세대로 다시 모은다(주 판정과 무관)
                            self.shadow_latches += 1
                            m.reset_generation()
                    self._shadow(put)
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
            req = self.monitor.issue_probe(time.monotonic_ns(), time.time_ns() + self.bias_ns)
            if self.shadow is not None:          # 같은 순번·nonce의 응답을 그림자도 검증할 수 있게 대기 항목을 복사
                self.shadow.pending_probes.update({req['seq']: self.monitor.pending_probes[req['seq']]})
                self._shadow(lambda m: m.note_issue(req['seq']) if hasattr(m, 'note_issue') else None)
                while len(self.shadow.pending_probes) > 64:
                    self.shadow.pending_probes.pop(min(self.shadow.pending_probes))
            return json.dumps(req)

    def rejects(self) -> Dict[str, int]:
        with self.lock:
            return dict(self.last_reject)

    def close(self):
        self.stop_event.set()
        self.poller.stop_event.set()


class ClockGate:
    """소비 측 판정: IndependentSyncWatchdog + 상태 전이 기록. 한 번 정상이 된 뒤의 실패는 프로세스가 재시작할 때까지 래치된다."""

    def __init__(self, max_age_s: float = CONSUMER_MAX_AGE_S, reprove_hold_s: Optional[float] = None):
        # [T-A] reprove_hold_s=None(기본)은 이전과 같다. 숫자면 '증명 실패'는 닫아 두기만 하고 그 시간 동안 연속 정상이면 다시 ok.
        if reprove_hold_s is None:
            self.watchdog = IndependentSyncWatchdog(max_monitor_age_s=max_age_s)
        else:
            self.watchdog = ReprovingWatchdog(max_age_s, reprove_hold_s)
        self.ok = False
        self.reason = 'SYNC_MONITOR_MISSING'
        self.status: Optional[Dict[str, Any]] = None

    def feed(self, status: Any, now_mono_ns: int):
        if isinstance(status, dict) and type(status.get('seq')) is int:
            before, first = self.watchdog.last_seq, self.watchdog.latched_reason
            self.watchdog.on_monitor_status(status, now_mono_ns)
            if first is not None:                      # 첫 래치 사유를 지킨다: 뒤에 온 상태의 사유로 덮지 않는다
                self.watchdog.latched_reason = first
            if self.watchdog.last_seq != before:
                self.status = status

    def latch(self, reason: str):
        """4C: 상태 하트비트를 기다리지 않고 지금 닫는다(증거 경로·결속 장애). 이미 래치됐으면 첫 사유를 둔다. 해제는 재시작뿐이다."""
        if self.watchdog.latched_reason is None:
            self.watchdog.latched_reason = reason

    def check(self, now_mono_ns: int) -> Optional[Tuple[bool, str]]:
        """전이가 있으면 (ok, reason), 없으면 None."""
        ok, reason = self.watchdog.check(now_mono_ns)
        changed = ok != self.ok or reason != self.reason
        self.ok, self.reason = ok, reason
        return (ok, reason) if changed else None

    @property
    def latched(self) -> Optional[str]:
        return self.watchdog.latched_reason

    @property
    def reproving(self) -> Optional[str]:
        """[T-A] 닫아 두고 다시 증명을 기다리는 중이면 그 첫 사유, 아니면 None."""
        return getattr(self.watchdog, 'interrupted', None) if self.watchdog.latched_reason is None else None

    @property
    def cuts(self) -> int:
        return getattr(self.watchdog, 'cuts', 0)

    def offsets(self) -> Tuple[Optional[int], Optional[int]]:
        if not self.ok or self.status is None:
            return None, None
        return self.status.get('offset_ns'), self.status.get('uncertainty_ns')
