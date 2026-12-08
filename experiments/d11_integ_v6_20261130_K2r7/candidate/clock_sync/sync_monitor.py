"""D5 P0-3 호스트 간 시계 동기화 감시기(SyncMonitor), 독립 만료 감시기(IndependentSyncWatchdog) 및 신선도 분리기.

최종 감사 반영(2026-11-28):
  1. Probe 오차 식 및 정수 나눗셈 보수성:
     - offset_ns = ((t2 - t1) + (t3 - t4)) // 2
     - asymmetry_bound_ns = ceil(RTT / 2) + (홀수 나노초 반올림 여유 1 ns)
  2. Probe 상한과 chrony 상한의 독립 결합(중복 합산·누락 배제):
     - Probe 상한: |probe_offset| + asymmetry_bound + drift_budget
     - chrony 상한(Central 기준 시): |c.system_time - e.system_time| + inc_disp + ceil(inc_delay/2) + drift_budget
     - worst_abs_error_ns = max(probe_worst_err, chrony_worst_err) <= 20_000_000 ns
  3. Edge 소스 신원 검증: central_ip 설정 시 Edge Reference ID == ipv4_to_chrony_ref_id(central_ip) 강제.
  4. 보안 강화: robot_id·central_session_id·probe_nonce(64-bit 난수)·seq를 HMAC-SHA256에 포함해
     로봇 간/세션 간/재전송 재생 공격을 차단(SROS2는 DDS 참가자·토픽 ACL, HMAC은 페이로드·로봇별 키 분리).
  5. 독립 안전 감시: Central SyncMonitor 종료·hang, Edge ClockHealth 종료, chronyd 무응답을 구분하고,
     IndependentSyncWatchdog가 감시 프로세스의 무응답/종료를 소비 측 단조 시계로 독립 검출한다.

단위: 모든 시각·오프셋·불확실성 [ns] (정수), 주파수/skew [ppm], TTL [s].
"""
from __future__ import annotations

import hashlib
import hmac
import json
import math
import secrets
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from chrony_parser import (
    ChronyParseError,
    ChronyTracking,
    SyncMode,
    ipv4_to_chrony_ref_id,
    parse_chronyc_csv,
)

CLOCK_LIMIT_NS = 20_000_000          # D3 Fence future_ns / StagingGuard clock_limit_ns와 동일 (20 ms, 완화 금지)
DEFAULT_CRYSTAL_SKEW_PPM = 50.0      # 수정 발진자 기본 편차 예산 [ppm]


def _canonical_health_bytes(payload: Dict[str, Any]) -> bytes:
    """HMAC 서명/검증용 정규 JSON 바이트(hmac_hex 필드 제외)."""
    body = {k: v for k, v in payload.items() if k != 'hmac_hex'}
    return json.dumps(body, sort_keys=True, separators=(',', ':'), allow_nan=False).encode('utf-8')


def sign_clock_health(payload: Dict[str, Any], secret_key: bytes) -> Dict[str, Any]:
    """ClockHealth/ClockProbe 메시지에 HMAC-SHA256 태그를 부여한다(키·태그는 로그에 남기지 않음)."""
    signed = dict(payload)
    signed['hmac_hex'] = hmac.new(secret_key, _canonical_health_bytes(signed), hashlib.sha256).hexdigest()
    return signed


def verify_clock_health_hmac(payload: Dict[str, Any], secret_key: bytes) -> bool:
    """상수 시간 비교로 HMAC-SHA256을 검증한다."""
    tag = payload.get('hmac_hex')
    if not isinstance(tag, str) or len(tag) != 64:
        return False
    try:
        expected = hmac.new(secret_key, _canonical_health_bytes(payload), hashlib.sha256).hexdigest()
    except (TypeError, ValueError):
        return False
    return hmac.compare_digest(tag.lower(), expected.lower())


@dataclass
class SyncConfig:
    robot_id: str = 'limo-01'                # 로봇별 키·메시지 격리용 식별자
    central_session_id: str = 'central-s1'   # Central 실행 세션 식별자(재시작 시 변경)
    clock_limit_ns: int = CLOCK_LIMIT_NS
    max_health_age_s: float = 2.0            # Edge/Central ClockHealth 및 Probe 유효기간
    max_chrony_ref_age_s: float = 300.0      # chrony Ref time 경과 한도
    jump_thresh_ns: int = 10_000_000         # |Δwall - Δboottime| > 10 ms → wall-clock step jump 판정
    suspend_thresh_ns: int = 200_000_000     # |Δboottime - Δmono| > 200 ms → suspend/resume 판정
    require_auth: bool = True                # HMAC 인증 필수(로봇별 분리 키)
    allow_internal_relative: bool = True     # Central local stratum(7F7F0101) 기반 내부 상대 동기 허용 여부
    edge_syncs_to_central: bool = True       # True면 Edge가 Central을 NTP 서버로 사용
    central_ip: Optional[str] = None         # 지정 시 Edge RefID가 central_ip의 chrony RefID와 일치해야 함
    expected_edge_ref_id: Optional[str] = None
    sim_time: bool = False                   # 실차/일반 분산 모드에서는 반드시 False


@dataclass
class HostClockSample:
    """한 호스트의 단일 시점 시계 스냅샷."""

    role: str
    robot_id: str
    sender_id: str
    boot_id: str
    session_id: str
    seq: int
    wall_ns: int
    mono_ns: int
    boottime_ns: int
    tracking: ChronyTracking
    rx_mono_ns: int


@dataclass
class ProbeMeasurement:
    """Central ↔ Edge 양방향 시간 측정 결과.

    t1: Central 송신, t2: Edge 수신, t3: Edge 응답 송신, t4: Central 수신.
    offset_ns = Edge_wall - Central_wall (+면 Edge가 앞섬).
    """

    seq: int
    probe_nonce: int
    edge_boot_id: str
    t1_c_mono_ns: int
    t1_c_wall_ns: int
    t2_e_wall_ns: int
    t2_e_mono_ns: int
    t3_e_wall_ns: int
    t3_e_mono_ns: int
    t4_c_mono_ns: int
    t4_c_wall_ns: int

    @property
    def rtt_ns(self) -> int:
        return (self.t4_c_mono_ns - self.t1_c_mono_ns) - (self.t3_e_mono_ns - self.t2_e_mono_ns)

    @property
    def _offset_numerator(self) -> int:
        return (self.t2_e_wall_ns - self.t1_c_wall_ns) + (self.t3_e_wall_ns - self.t4_c_wall_ns)

    @property
    def offset_ns(self) -> int:
        """추정된 상대 오프셋: Edge wall - Central wall (+면 Edge가 앞섬)."""
        return self._offset_numerator // 2

    @property
    def asymmetry_bound_ns(self) -> int:
        """편도 비대칭 상한 ceil(RTT / 2) + 홀수 나노초 정수 나눗셈 보수 여유(1 ns)."""
        half_ceil = (max(0, self.rtt_ns) + 1) // 2
        odd_slack = 1 if (self._offset_numerator % 2) != 0 else 0
        return half_ceil + odd_slack


@dataclass
class SyncDecision:
    """SyncMonitor 평가 결과."""

    ok: bool
    reason: str
    sync_mode: SyncMode
    offset_ns: Optional[int]
    uncertainty_ns: Optional[int]
    worst_abs_error_ns: Optional[int]
    probe_rtt_ns: Optional[int]
    drift_budget_ns: int
    latched_fault: Optional[str]
    edge_boot_id: Optional[str]
    edge_session_id: Optional[str]
    chrony_worst_ns: Optional[int] = None   # [T-A] chrony 상한(B). 출력 전용: 판정식은 그대로이고, 어느 상한이 넘었는지 알리는 값


class SyncMonitor:
    """Central–Edge 시계 동기화 및 무결성 감시기(fail-closed)."""

    def __init__(self, cfg: Optional[SyncConfig] = None, auth_key: Optional[bytes] = None):
        self.cfg = cfg or SyncConfig()
        if self.cfg.sim_time:
            raise ValueError('SIM_TIME_MUST_USE_GAZEBO_CONTRACT')
        if self.cfg.require_auth and (not auth_key or len(auth_key) < 16):
            raise ValueError('AUTH_KEY_REQUIRED_MIN_16B')
        self.auth_key = auth_key

        self.expected_ref_id: Optional[str] = None
        if self.cfg.expected_edge_ref_id:
            self.expected_ref_id = self.cfg.expected_edge_ref_id.upper()
        elif self.cfg.central_ip:
            self.expected_ref_id = ipv4_to_chrony_ref_id(self.cfg.central_ip)

        self.central_sample: Optional[HostClockSample] = None
        self.edge_sample: Optional[HostClockSample] = None
        self.last_probe: Optional[ProbeMeasurement] = None
        self.central_chrony_error: Optional[Tuple[int, str]] = None
        self.edge_chrony_error: Optional[Tuple[int, str]] = None

        self.edge_ref_id_initial: Optional[str] = None
        self.central_ref_id_initial: Optional[str] = None
        self.latched_fault: Optional[str] = None
        self.pending_probes: Dict[int, Tuple[int, int, int]] = {}  # seq -> (t1_mono, t1_wall, nonce)
        self.next_probe_seq = 1
        self.last_bounds = (None, None, 0)       # [R4m6] 최근 계산한 오프셋 구간(기록용)
        self.anomaly_count, self.last_anomaly = 0, None   # [T-A] 표본에서 본 동기 이상(출력 전용, 아래 _note_anomaly)
        self.status_seq = 0
        self.counts: Dict[str, int] = {}

    def _inc(self, key: str) -> None:
        self.counts[key] = self.counts.get(key, 0) + 1

    def reset_generation(self, new_central_session_id: Optional[str] = None) -> None:
        """새 세션/세대 개시 시에만 래치를 해제한다."""
        if new_central_session_id:
            self.cfg.central_session_id = new_central_session_id
        self.latched_fault = None
        self.edge_sample = None
        self.last_probe = None
        self.central_chrony_error = None
        self.edge_chrony_error = None
        self.edge_ref_id_initial = None
        self.pending_probes.clear()
        self.anomaly_count, self.last_anomaly = 0, None

    def _chrony_bound(self, c: HostClockSample, e: HostClockSample, drift_ns: int) -> int:
        """Bound B: chrony 추정 + 미적용 slew 잔차(system_time) 기반 상대 오차 상한 [ns]."""
        if self.cfg.edge_syncs_to_central:
            # Central이 Edge에 제공하는 시계는 (Central_wall + c.system_time_ns).
            # Edge 시계는 (Central_chronyd_true - e.system_time_ns)이므로 상대 편차는 (c.system_time_ns - e.system_time_ns).
            chrony_rel_est = c.tracking.system_time_ns - e.tracking.system_time_ns
            inc_delay = max(0, e.tracking.root_delay_ns - c.tracking.root_delay_ns)
            inc_disp = max(0, e.tracking.root_dispersion_ns - c.tracking.root_dispersion_ns)
            return abs(chrony_rel_est) + inc_disp + ((inc_delay + 1) // 2) + drift_ns
        return e.tracking.error_bound_ns + c.tracking.error_bound_ns + drift_ns

    def sample_anomaly(self) -> Optional[str]:
        """[T-A] 만료 판정과 무관하게, 지금 가진 표본 자체가 동기 이상을 말하는가. 출력 전용이며 이 감시기의 판정·래치는 바꾸지 않는다.

        왜 필요한가: evaluate()는 상태·프로브 만료를 먼저 돌려주므로, 만료 중에 생겼다 사라진 이상은 판정 사유로 드러나지 않는다.
        기준 시각 노후는 표본 자신의 wall 시각으로, chrony 상한은 표본 나이에 따른 drift 항 없이 본다(만료 자체를 이상으로 세지 않게).
        """
        c, e = self.central_sample, self.edge_sample
        for name, s in (('CENTRAL', c), ('EDGE', e)):
            if s is None:
                continue
            if s.tracking.sync_mode == SyncMode.UNSYNCED:
                return f'{name}_CLOCK_UNSYNCED'
            if (s.wall_ns / 1e9) - s.tracking.ref_time_epoch_s > self.cfg.max_chrony_ref_age_s:
                return f'{name}_REF_TIME_STALE'
            if s.tracking.sync_mode == SyncMode.INTERNAL_RELATIVE and not self.cfg.allow_internal_relative:
                return 'EXTERNAL_UTC_REQUIRED'
        if e is not None and self.expected_ref_id is not None:
            if e.tracking.reference_id != self.expected_ref_id:
                return 'EDGE_UNEXPECTED_REF_SOURCE'
            if self.cfg.central_ip and e.tracking.reference_name and e.tracking.reference_name != self.cfg.central_ip:
                return 'EDGE_UNEXPECTED_REF_IP'
        if c is not None and e is not None and self._chrony_bound(c, e, 0) > self.cfg.clock_limit_ns:
            return 'CHRONY_BOUND_EXCEEDS_LIMIT'
        return None

    def _note_anomaly(self) -> None:
        """표본을 받을 때마다 센다. 평가 주기 사이에 몰려 온 표본(재연결 backlog)의 이상도 놓치지 않는다."""
        why = self.sample_anomaly()
        if why is not None:
            self.anomaly_count += 1
            self.last_anomaly = why

    def _latch(self, reason: str) -> str:
        if self.latched_fault is None:
            self.latched_fault = reason
        self._inc(f'latch_{reason}')
        return reason

    def report_central_chrony_error(self, err: str, now_mono_ns: int) -> None:
        """Central chronyd 무응답/실패를 Edge 만료·SyncMonitor 종료와 구분해 기록한다."""
        self.central_chrony_error = (now_mono_ns, err)
        self._inc('central_chrony_error')

    def report_edge_chrony_error(self, err: str, now_mono_ns: int) -> None:
        self.edge_chrony_error = (now_mono_ns, err)
        self._inc('edge_chrony_error')

    def _validate_sample_fields(self, msg: Dict[str, Any]) -> Tuple[int, int, int, int, ChronyTracking]:
        for k in ('seq', 'wall_ns', 'mono_ns', 'boottime_ns'):
            v = msg.get(k)
            if type(v) is not int or v < 0:
                raise ValueError(f'BAD_INT_FIELD:{k}')
        for k in ('role', 'robot_id', 'sender_id', 'boot_id', 'session_id'):
            v = msg.get(k)
            if not isinstance(v, str) or not v:
                raise ValueError(f'BAD_STR_FIELD:{k}')
        if msg['robot_id'] != self.cfg.robot_id:
            raise ValueError('ROBOT_ID_MISMATCH')
        csv_line = msg.get('chrony_csv')
        if not isinstance(csv_line, str):
            raise ChronyParseError('MISSING_CHRONY_CSV')
        tr = parse_chronyc_csv(csv_line)
        return msg['seq'], msg['wall_ns'], msg['mono_ns'], msg['boottime_ns'], tr

    def _check_clock_continuity(self, prev: Optional[HostClockSample], curr: HostClockSample, prefix: str) -> Optional[str]:
        if prev is None:
            return None
        if curr.boot_id != prev.boot_id:
            return self._latch(f'{prefix}_BOOT_CHANGED')
        if curr.session_id != prev.session_id:
            return self._latch(f'{prefix}_SESSION_CHANGED')
        if curr.mono_ns < prev.mono_ns:
            return self._latch(f'{prefix}_MONOTONIC_REGRESSED')
        dm = curr.mono_ns - prev.mono_ns
        db = curr.boottime_ns - prev.boottime_ns
        dw = curr.wall_ns - prev.wall_ns
        if abs(db - dm) > self.cfg.suspend_thresh_ns:
            return self._latch(f'{prefix}_SUSPEND_RESUME')
        if abs(dw - db) > self.cfg.jump_thresh_ns:
            return self._latch(f'{prefix}_WALL_STEP_JUMP')
        return None

    def update_central(self, msg: Dict[str, Any], now_mono_ns: int) -> Optional[str]:
        if self.cfg.require_auth and not verify_clock_health_hmac(msg, self.auth_key):
            self._inc('central_bad_hmac')
            return 'CENTRAL_HEALTH_AUTH_FAILED'
        try:
            seq, wall_ns, mono_ns, boottime_ns, tr = self._validate_sample_fields(msg)
        except (ValueError, ChronyParseError) as exc:
            self._inc('central_parse_error')
            return f'CENTRAL_BAD_HEALTH:{exc}'
        if msg['role'] != 'central':
            return 'CENTRAL_BAD_ROLE'
        prev = self.central_sample
        if prev is not None and msg['boot_id'] == prev.boot_id and msg['session_id'] == prev.session_id and seq <= prev.seq:
            self._inc('central_stale_seq')
            return 'CENTRAL_STALE_SEQ'

        self.central_chrony_error = None
        curr = HostClockSample('central', msg['robot_id'], msg['sender_id'], msg['boot_id'], msg['session_id'],
                               seq, wall_ns, mono_ns, boottime_ns, tr, now_mono_ns)
        jump = self._check_clock_continuity(prev, curr, 'CENTRAL')
        self.central_sample = curr
        self._note_anomaly()
        if self.central_ref_id_initial is None and tr.sync_mode != SyncMode.UNSYNCED:
            self.central_ref_id_initial = tr.reference_id
        elif (self.central_ref_id_initial is not None and tr.sync_mode != SyncMode.UNSYNCED
              and tr.reference_id != self.central_ref_id_initial):
            return self._latch('CENTRAL_NTP_SOURCE_CHANGED')
        return jump

    def update_edge_health(self, msg: Dict[str, Any], now_mono_ns: int) -> Optional[str]:
        if self.cfg.require_auth and not verify_clock_health_hmac(msg, self.auth_key):
            self._inc('edge_bad_hmac')
            return 'EDGE_HEALTH_AUTH_FAILED'
        try:
            seq, wall_ns, mono_ns, boottime_ns, tr = self._validate_sample_fields(msg)
        except (ValueError, ChronyParseError) as exc:
            self._inc('edge_parse_error')
            return f'EDGE_BAD_HEALTH:{exc}'
        if msg['role'] != 'edge':
            return 'EDGE_BAD_ROLE'
        prev = self.edge_sample
        if prev is not None and msg['boot_id'] == prev.boot_id and msg['session_id'] == prev.session_id and seq <= prev.seq:
            self._inc('edge_stale_seq')
            return 'EDGE_STALE_SEQ'

        self.edge_chrony_error = None
        curr = HostClockSample('edge', msg['robot_id'], msg['sender_id'], msg['boot_id'], msg['session_id'],
                               seq, wall_ns, mono_ns, boottime_ns, tr, now_mono_ns)
        jump = self._check_clock_continuity(prev, curr, 'EDGE')
        self.edge_sample = curr
        self._note_anomaly()
        if self.edge_ref_id_initial is None and tr.sync_mode != SyncMode.UNSYNCED:
            self.edge_ref_id_initial = tr.reference_id
        elif (self.edge_ref_id_initial is not None and tr.sync_mode != SyncMode.UNSYNCED
              and tr.reference_id != self.edge_ref_id_initial):
            return self._latch('EDGE_NTP_SOURCE_CHANGED')
        return jump

    def issue_probe(self, now_mono_ns: int, now_wall_ns: int) -> Dict[str, Any]:
        """Central이 Edge로 보낼 양방향 프로브 요청(robot_id·session·nonce 바인딩)."""
        seq = self.next_probe_seq
        self.next_probe_seq += 1
        nonce = secrets.randbits(64)
        self.pending_probes[seq] = (now_mono_ns, now_wall_ns, nonce)
        if len(self.pending_probes) > 64:
            self.pending_probes.pop(min(self.pending_probes), None)
        req = {
            'robot_id': self.cfg.robot_id,
            'central_session_id': self.cfg.central_session_id,
            'seq': seq,
            'probe_nonce': nonce,
            't1_c_mono_ns': now_mono_ns,
            't1_c_wall_ns': now_wall_ns,
        }
        return sign_clock_health(req, self.auth_key) if self.cfg.require_auth else req

    def on_probe_reply(self, reply: Dict[str, Any], now_mono_ns: int, now_wall_ns: int) -> Optional[str]:
        """Edge 프로브 응답 수신: HMAC, robot_id, central_session_id, nonce, seq 검증."""
        if self.cfg.require_auth and not verify_clock_health_hmac(reply, self.auth_key):
            self._inc('probe_bad_hmac')
            return 'PROBE_AUTH_FAILED'
        try:
            if reply.get('robot_id') != self.cfg.robot_id:
                return 'PROBE_ROBOT_MISMATCH'
            if reply.get('central_session_id') != self.cfg.central_session_id:
                return 'PROBE_SESSION_MISMATCH'
            seq = int(reply['seq'])
            nonce = int(reply['probe_nonce'])
            t2_w, t2_m = int(reply['t2_e_wall_ns']), int(reply['t2_e_mono_ns'])
            t3_w, t3_m = int(reply['t3_e_wall_ns']), int(reply['t3_e_mono_ns'])
            boot_id = str(reply['boot_id'])
        except (KeyError, ValueError, TypeError):
            self._inc('probe_malformed')
            return 'PROBE_MALFORMED'
        sent = self.pending_probes.get(seq)
        if sent is None:
            self._inc('probe_unknown_seq')
            return 'PROBE_UNKNOWN_OR_REPLAYED'
        t1_m, t1_w, expected_nonce = sent
        if nonce != expected_nonce:
            self._inc('probe_nonce_mismatch')
            return 'PROBE_NONCE_MISMATCH'
        self.pending_probes.pop(seq, None)
        if t3_m < t2_m or now_mono_ns < t1_m:
            return 'PROBE_NON_MONOTONIC'
        pm = ProbeMeasurement(seq, nonce, boot_id, t1_m, t1_w, t2_w, t2_m, t3_w, t3_m, now_mono_ns, now_wall_ns)
        if pm.rtt_ns < 0:
            return 'PROBE_NEGATIVE_RTT'
        if self.edge_sample is not None and boot_id != self.edge_sample.boot_id:
            return self._latch('EDGE_BOOT_CHANGED')
        self.last_probe = pm
        return None

    def _compute_drift_budget_ns(self, age_ns: int) -> int:
        ppm = DEFAULT_CRYSTAL_SKEW_PPM
        if self.central_sample is not None:
            ppm = max(ppm, self.central_sample.tracking.effective_skew_ppm)
        if self.edge_sample is not None:
            ppm += max(DEFAULT_CRYSTAL_SKEW_PPM, self.edge_sample.tracking.effective_skew_ppm)
        else:
            ppm += DEFAULT_CRYSTAL_SKEW_PPM
        return int(math.ceil(max(0, age_ns) * (ppm * 1e-6)))

    def _probe_bound(self, now_mono_ns: int, p: ProbeMeasurement, p_age: int):
        """(오프셋 추정, 불확실도, 최악 |오차| 상한, drift 항, 실패 사유) [ns]. 원본(A): 가장 최근 프로브 하나."""
        drift = self._compute_drift_budget_ns(max(p_age, 0))
        offset = p.offset_ns
        unc = p.asymmetry_bound_ns + drift
        self.last_bounds = (offset - unc, offset + unc, 1)
        return offset, unc, abs(offset) + unc, drift, None

    def evaluate(self, now_mono_ns: int) -> SyncDecision:
        if self.latched_fault is not None:
            return SyncDecision(False, self.latched_fault, SyncMode.UNSYNCED, None, None, None, None, 0,
                                self.latched_fault,
                                self.edge_sample.boot_id if self.edge_sample else None,
                                self.edge_sample.session_id if self.edge_sample else None)

        if self.central_chrony_error is not None:
            return SyncDecision(False, 'CENTRAL_CHRONYD_UNRESPONSIVE', SyncMode.UNSYNCED, None, None, None, None, 0, None,
                                self.edge_sample.boot_id if self.edge_sample else None,
                                self.edge_sample.session_id if self.edge_sample else None)
        if self.edge_chrony_error is not None:
            return SyncDecision(False, 'EDGE_CHRONYD_UNRESPONSIVE', SyncMode.UNSYNCED, None, None, None, None, 0, None,
                                self.edge_sample.boot_id if self.edge_sample else None,
                                self.edge_sample.session_id if self.edge_sample else None)

        c, e, p = self.central_sample, self.edge_sample, self.last_probe
        if c is None:
            return SyncDecision(False, 'CENTRAL_HEALTH_MISSING', SyncMode.UNSYNCED, None, None, None, None, 0, None, None, None)
        if e is None:
            return SyncDecision(False, 'EDGE_HEALTH_MISSING', SyncMode.UNSYNCED, None, None, None, None, 0, None, None, None)
        if p is None:
            return SyncDecision(False, 'CLOCK_PROBE_MISSING', SyncMode.UNSYNCED, None, None, None, None, 0, None, e.boot_id, e.session_id)

        max_age_ns = int(self.cfg.max_health_age_s * 1_000_000_000)
        c_age = now_mono_ns - c.rx_mono_ns
        e_age = now_mono_ns - e.rx_mono_ns
        p_age = now_mono_ns - p.t4_c_mono_ns
        if c_age > max_age_ns:
            return SyncDecision(False, 'CENTRAL_HEALTH_EXPIRED', SyncMode.UNSYNCED, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)
        if e_age > max_age_ns:
            return SyncDecision(False, 'EDGE_HEALTH_EXPIRED', SyncMode.UNSYNCED, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)
        if p_age > max_age_ns:
            return SyncDecision(False, 'CLOCK_PROBE_EXPIRED', SyncMode.UNSYNCED, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)

        c_mode = c.tracking.sync_mode
        e_mode = e.tracking.sync_mode
        if c_mode == SyncMode.UNSYNCED:
            return SyncDecision(False, 'CENTRAL_CLOCK_UNSYNCED', SyncMode.UNSYNCED, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)
        if e_mode == SyncMode.UNSYNCED:
            return SyncDecision(False, 'EDGE_CLOCK_UNSYNCED', SyncMode.UNSYNCED, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)

        effective_mode = SyncMode.INTERNAL_RELATIVE if (
            c_mode == SyncMode.INTERNAL_RELATIVE or e_mode == SyncMode.INTERNAL_RELATIVE
        ) else SyncMode.EXTERNAL_UTC
        if effective_mode == SyncMode.INTERNAL_RELATIVE and not self.cfg.allow_internal_relative:
            return SyncDecision(False, 'EXTERNAL_UTC_REQUIRED', effective_mode, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)

        if self.expected_ref_id is not None:
            if e.tracking.reference_id != self.expected_ref_id:
                return SyncDecision(False, 'EDGE_UNEXPECTED_REF_SOURCE', effective_mode, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)
            if self.cfg.central_ip and e.tracking.reference_name and e.tracking.reference_name != self.cfg.central_ip:
                return SyncDecision(False, 'EDGE_UNEXPECTED_REF_IP', effective_mode, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)

        if (c.wall_ns / 1e9) - c.tracking.ref_time_epoch_s > self.cfg.max_chrony_ref_age_s:
            return SyncDecision(False, 'CENTRAL_REF_TIME_STALE', effective_mode, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)
        if (e.wall_ns / 1e9) - e.tracking.ref_time_epoch_s > self.cfg.max_chrony_ref_age_s:
            return SyncDecision(False, 'EDGE_REF_TIME_STALE', effective_mode, None, None, None, p.rtt_ns, 0, None, e.boot_id, e.session_id)

        health_drift_ns = self._compute_drift_budget_ns(max(c_age, e_age, 0))

        # Bound A: 양방향 프로브 실측 오차 상한 (중복 합산 없음). [R4m6] 계산만 _probe_bound로 옮겼다 — 후보는 이 메서드만 바꾼다.
        probe_offset, probe_unc, probe_worst_err, probe_drift_ns, probe_fault = self._probe_bound(now_mono_ns, p, p_age)
        if probe_fault is not None:
            return SyncDecision(False, probe_fault, effective_mode, None, None, None, p.rtt_ns, probe_drift_ns,
                                self.latched_fault, e.boot_id, e.session_id)

        # Bound B: chrony 추정 + 미적용 slew 잔차(system_time) 기반 상대 오차 상한(식은 _chrony_bound)
        chrony_worst_err = self._chrony_bound(c, e, health_drift_ns)

        worst_err = max(probe_worst_err, chrony_worst_err)
        # StagingGuard(abs(offset) + uncertainty <= limit)와 DataFreshnessEvaluator가 동일 상한을 보도록 정합
        effective_unc = max(probe_unc, worst_err - abs(probe_offset))

        if worst_err > self.cfg.clock_limit_ns:
            return SyncDecision(False, 'CLOCK_OFFSET_EXCEEDS_LIMIT', effective_mode,
                                probe_offset, effective_unc, worst_err, p.rtt_ns, max(probe_drift_ns, health_drift_ns),
                                None, e.boot_id, e.session_id, chrony_worst_err)

        return SyncDecision(True, 'OK', effective_mode, probe_offset, effective_unc, worst_err,
                            p.rtt_ns, max(probe_drift_ns, health_drift_ns), None, e.boot_id, e.session_id, chrony_worst_err)

    def emit_status_heartbeat(self, now_mono_ns: int) -> Dict[str, Any]:
        """IndependentSyncWatchdog에 전달할 주기 상태 하트비트 생성."""
        dec = self.evaluate(now_mono_ns)
        self.status_seq += 1
        return {
            'robot_id': self.cfg.robot_id,
            'central_session_id': self.cfg.central_session_id,
            'seq': self.status_seq,
            'issued_mono_ns': now_mono_ns,
            'ok': dec.ok,
            'reason': dec.reason,
            'sync_mode': dec.sync_mode.value,
            'offset_ns': dec.offset_ns,
            'uncertainty_ns': dec.uncertainty_ns,
            'worst_abs_error_ns': dec.worst_abs_error_ns,
            'latched_fault': dec.latched_fault,
            'chrony_worst_ns': dec.chrony_worst_ns,      # [T-A] 같은 평가의 chrony 상한(출력 전용)
            'anomaly_count': self.anomaly_count,         # [T-A] 표본에서 본 동기 이상 누적(출력 전용)
            'anomaly': self.last_anomaly,
        }


class IndependentSyncWatchdog:
    """소비 측(안전 게이트/어댑터) 독립 감시기.

    왜 필요한가:
      Central SyncMonitor 프로세스가 SIGKILL로 죽거나 SIGSTOP/교착으로 멈추면(hang),
      스스로 '실패' 메시지를 보내지 못한다. 이 클래스는 소비 측 자신의 CLOCK_MONOTONIC만으로
      상태 갱신 만료(SYNC_MONITOR_EXPIRED)를 독립 검출해 fail-closed로 차단한다.
    """

    def __init__(self, max_monitor_age_s: float = 1.0):
        self.max_monitor_age_ns = int(max_monitor_age_s * 1_000_000_000)
        self.last_rx_mono_ns: Optional[int] = None
        self.last_seq: int = 0
        self.last_session_id: Optional[str] = None
        self.last_status: Optional[Dict[str, Any]] = None
        self.had_ok: bool = False
        self.latched_reason: Optional[str] = None

    def reset(self) -> None:
        self.last_rx_mono_ns = None
        self.last_seq = 0
        self.last_session_id = None
        self.last_status = None
        self.had_ok = False
        self.latched_reason = None

    def on_monitor_status(self, status: Dict[str, Any], rx_mono_ns: int) -> None:
        sid = status.get('central_session_id')
        seq = int(status.get('seq', 0))
        if self.last_session_id is not None and sid != self.last_session_id:
            self.latched_reason = 'SYNC_MONITOR_RESTARTED'
            return
        if seq <= self.last_seq:
            return
        self.last_session_id = sid
        self.last_seq = seq
        self.last_rx_mono_ns = rx_mono_ns
        self.last_status = dict(status)
        if status.get('ok'):
            self.had_ok = True
        elif status.get('latched_fault') or (self.had_ok and self._latches(status)):
            self.latched_reason = str(status.get('reason') or 'SYNC_MONITOR_REPORTED_FAIL')

    def _latches(self, status: Dict[str, Any]) -> bool:
        """한 번 정상 뒤의 실패를 영구 래치할지. 기본은 항상 래치(T-A를 켠 감시기만 clock_reprove에서 바꾼다)."""
        return True

    def check(self, now_mono_ns: int) -> Tuple[bool, str]:
        if self.latched_reason is not None:
            return False, self.latched_reason
        if self.last_rx_mono_ns is None or self.last_status is None:
            return False, 'SYNC_MONITOR_MISSING'
        if (now_mono_ns - self.last_rx_mono_ns) > self.max_monitor_age_ns:
            self.latched_reason = 'SYNC_MONITOR_EXPIRED'
            return False, self.latched_reason
        if not self.last_status.get('ok'):
            return False, str(self.last_status.get('reason') or 'SYNC_NOT_OK')
        return True, 'OK'


class DataFreshnessEvaluator:
    """원본 sensor header.stamp 보존 + End-to-End 나이 vs Central 내부 processing age 분리 계산기."""

    def __init__(self, future_ns: int = CLOCK_LIMIT_NS):
        self.future_ns = future_ns

    def evaluate_sample(self, sensor_stamp_ns: int, central_rx_mono_ns: int,
                        now_mono_ns: int, central_wall_ns: int,
                        sync: SyncDecision, limit_ns: int) -> Dict[str, Any]:
        processing_age_ns = max(0, now_mono_ns - central_rx_mono_ns)
        if not sync.ok or sync.offset_ns is None or sync.uncertainty_ns is None:
            return {
                'ok': False,
                'reason': sync.reason,
                'original_stamp_ns': sensor_stamp_ns,
                'processing_age_ns': processing_age_ns,
                'e2e_age_est_ns': None,
                'e2e_age_worst_ns': None,
            }
        est_tx_central_ns = sensor_stamp_ns - sync.offset_ns
        e2e_age_est_ns = central_wall_ns - est_tx_central_ns
        e2e_age_worst_ns = e2e_age_est_ns + sync.uncertainty_ns
        future_worst_ns = (est_tx_central_ns - central_wall_ns) + sync.uncertainty_ns

        if future_worst_ns > self.future_ns:
            reason, ok = 'FUTURE', False
        elif e2e_age_worst_ns > limit_ns:
            reason, ok = 'STALE', False
        else:
            reason, ok = 'OK', True

        return {
            'ok': ok,
            'reason': reason,
            'original_stamp_ns': sensor_stamp_ns,
            'processing_age_ns': processing_age_ns,
            'e2e_age_est_ns': e2e_age_est_ns,
            'e2e_age_worst_ns': e2e_age_worst_ns,
        }


class GazeboSimClockContract:
    """Gazebo(/clock, use_sim_time=true) 전용 분리 계약 — 실차 SyncMonitor와 절대 혼합하지 않는다."""

    def __init__(self, max_clock_stall_s: float = 1.0):
        self.max_clock_stall_s = max_clock_stall_s
        self.last_sim_ns: Optional[int] = None
        self.last_rx_mono_ns: Optional[int] = None

    def on_clock(self, sim_ns: int, now_mono_ns: int) -> Optional[str]:
        if sim_ns < 0:
            return 'SIM_CLOCK_NEGATIVE'
        if self.last_sim_ns is not None and sim_ns < self.last_sim_ns:
            return 'SIM_CLOCK_REGRESSED'
        self.last_sim_ns = sim_ns
        self.last_rx_mono_ns = now_mono_ns
        return None

    def is_fresh(self, now_mono_ns: int) -> Tuple[bool, str]:
        if self.last_sim_ns is None or self.last_rx_mono_ns is None:
            return False, 'SIM_CLOCK_MISSING'
        if (now_mono_ns - self.last_rx_mono_ns) > int(self.max_clock_stall_s * 1_000_000_000):
            return False, 'SIM_CLOCK_STALLED'
        return True, 'OK'
