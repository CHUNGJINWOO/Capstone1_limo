"""chrony 4.2 출력 파서 및 시계 동기화 오차 상한 계산기.

왜 필요한가:
  1. chronyc -c tracking(CSV 14열)을 Decimal 기반 정수 나노초로 정확히 파싱해
     부동소수점 반올림 오차, NaN/Inf, 음수 지연, 파싱 실패, 응답 지연을 즉시 거른다(fail-closed).
  2. chrony 공식 문서(4.2 client.c) 기준으로 '추정된 주파수·오프셋(last_offset, freq_ppm, skew_ppm)'과
     '실제 커널 시계에 아직 반영되지 않은 잔여 slew 오차(system_time_s)'를 구분한다.
  3. local stratum(Reference ID 7F7F0101) 사용 시 '외부 UTC 미동기 · 내부 상대 동기 가능' 상태를
     '외부 UTC 동기'로 오인하지 않도록 SyncMode를 분리한다.
  4. Edge가 Central을 시간 기준으로 삼을 때 IPv4 주소를 chrony Reference ID(8자리 16진수)로
     변환해 실제 소스 신원을 검증할 수 있게 한다.

단위: 시간 오프셋/지연/분산 [ns] (정수), 주파수/skew [ppm], Ref time [s, UTC epoch].
"""
from __future__ import annotations

import enum
import ipaddress
import math
import re
import subprocess
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation, ROUND_CEILING, ROUND_HALF_UP

LOCAL_REF_ID = '7F7F0101'
UNSYNC_REF_ID = '00000000'
_NS_SCALE = Decimal('1000000000')


class SyncMode(enum.Enum):
    """호스트 자신의 chrony 동기화 상태 분류."""

    UNSYNCED = 'UNSYNCED'                  # 미동기(00000000, Leap!=Normal, Stratum 0/16, 만료 등)
    INTERNAL_RELATIVE = 'INTERNAL_RELATIVE'  # local stratum(7F7F0101) 또는 사설 내부 마스터 — 외부 UTC 아님
    EXTERNAL_UTC = 'EXTERNAL_UTC'          # 외부 NTP(Stratum 1~9 등) 기반 UTC 동기


def ipv4_to_chrony_ref_id(ip_str: str) -> str:
    """IPv4 주소를 chrony Reference ID(대문자 8자리 16진수)로 변환한다."""
    addr = ipaddress.IPv4Address(ip_str.strip())
    return addr.packed.hex().upper()


@dataclass(frozen=True)
class ChronyTracking:
    """chronyc tracking 1회 측정의 정규화 결과.

    참고: chrony 4.2 client.c 기준 system_time_ns는 'true_time - system_clock' 부호를 따른다.
    즉, 양수(+)면 시스템 시계가 참 시간보다 느림(slow), 음수(-)면 빠름(fast)이다.
    """

    reference_id: str
    reference_name: str
    stratum: int
    ref_time_epoch_s: float
    system_time_ns: int          # 실제 보정 상태: 커널 시계에 아직 남은 미보정 slew 오차 (느리면 +, 빠르면 -)
    last_offset_ns: int          # 최근 측정 오프셋 (추정치)
    rms_offset_ns: int
    frequency_ppm: float         # 보정 중인 크리스탈 고유 편차 (fast +, slow -)
    residual_freq_ppm: float
    skew_ppm: float              # 주파수 추정 오차 상한 (>= 0)
    root_delay_ns: int           # 상위 Stratum-1까지 왕복 지연 (>= 0)
    root_dispersion_ns: int      # 누적 측정 불확실성 (>= 0)
    update_interval_s: float
    leap_status: str             # 'Normal' | 'Insert second' | 'Delete second' | 'Not synchronised'

    @property
    def sync_mode(self) -> SyncMode:
        """외부 UTC 동기와 내부 상대 동기(local stratum)를 명확히 구분한다."""
        if self.leap_status != 'Normal':
            return SyncMode.UNSYNCED
        if self.reference_id == UNSYNC_REF_ID or self.stratum <= 0 or self.stratum >= 16:
            return SyncMode.UNSYNCED
        if self.reference_id == LOCAL_REF_ID:
            return SyncMode.INTERNAL_RELATIVE
        return SyncMode.EXTERNAL_UTC

    @property
    def error_bound_ns(self) -> int:
        """chrony 공식 문서 상한식: |system_time| + root_dispersion + ceil(0.5 * root_delay)."""
        return abs(self.system_time_ns) + self.root_dispersion_ns + ((self.root_delay_ns + 1) // 2)

    @property
    def effective_skew_ppm(self) -> float:
        """측정 간 drift budget 계산용 주파수 불확실성 상한 [ppm]."""
        return max(0.0, float(self.skew_ppm)) + abs(float(self.residual_freq_ppm))


class ChronyParseError(ValueError):
    """chronyc 출력 손상, NaN/Inf, 비정상 값 등 fail-closed 파싱 예외."""


def _finite_float(raw: str, name: str) -> float:
    try:
        v = float(raw.strip())
    except (ValueError, TypeError) as exc:
        raise ChronyParseError(f'INVALID_FLOAT:{name}') from exc
    if not math.isfinite(v):
        raise ChronyParseError(f'NON_FINITE:{name}')
    return v


def _decimal_sec_to_ns(raw: str, name: str, allow_negative: bool = True, ceil_bound: bool = False) -> int:
    """Decimal 기반으로 초 문자열을 정확한 정수 나노초로 변환한다(이진 부동소수점 반올림 오차 배제)."""
    s = raw.strip()
    try:
        d = Decimal(s)
    except (InvalidOperation, ValueError) as exc:
        raise ChronyParseError(f'INVALID_DECIMAL:{name}') from exc
    if not d.is_finite():
        raise ChronyParseError(f'NON_FINITE:{name}')
    if not allow_negative and d < 0:
        raise ChronyParseError(f'NEGATIVE_VALUE:{name}')
    if abs(d) > Decimal('315360000'):
        raise ChronyParseError(f'OUT_OF_RANGE:{name}')
    rounding = ROUND_CEILING if ceil_bound else ROUND_HALF_UP
    return int((d * _NS_SCALE).to_integral_value(rounding=rounding))


def parse_chronyc_csv(line: str) -> ChronyTracking:
    """chronyc -c tracking 단일 행(14열 CSV)을 엄격히 파싱한다.

    chrony 4.2 client.c (process_cmd_tracking + print_report csv_mode) 열 순서:
      [0] Reference ID (8자리 16진수)
      [1] Reference name/IP
      [2] Stratum (정수)
      [3] Ref time (UTC epoch 초)
      [4] System time (초, %.9f — slow이면 양수, fast이면 음수)
      [5] Last offset (초)
      [6] RMS offset (초)
      [7] Frequency (ppm — fast이면 양수, slow이면 음수)
      [8] Residual freq (ppm)
      [9] Skew (ppm)
      [10] Root delay (초)
      [11] Root dispersion (초)
      [12] Update interval (초)
      [13] Leap status (문자열)
    """
    if not isinstance(line, str) or not line.strip():
        raise ChronyParseError('EMPTY_OUTPUT')
    lines = [ln.strip() for ln in line.strip().splitlines() if ln.strip()]
    if len(lines) != 1:
        raise ChronyParseError('UNEXPECTED_LINE_COUNT')
    cols = [c.strip() for c in lines[0].split(',')]
    if len(cols) != 14:
        raise ChronyParseError(f'BAD_COLUMN_COUNT:{len(cols)}')

    ref_id = cols[0].upper()
    if not re.fullmatch(r'[0-9A-F]{8}', ref_id):
        raise ChronyParseError('INVALID_REF_ID')
    try:
        stratum = int(cols[2])
    except ValueError as exc:
        raise ChronyParseError('INVALID_STRATUM') from exc
    if stratum < 0 or stratum > 16:
        raise ChronyParseError('STRATUM_OUT_OF_RANGE')

    ref_time_s = _finite_float(cols[3], 'ref_time')
    if ref_time_s < 0.0:
        raise ChronyParseError('NEGATIVE_REF_TIME')

    sys_time_ns = _decimal_sec_to_ns(cols[4], 'system_time', allow_negative=True, ceil_bound=False)
    last_offset_ns = _decimal_sec_to_ns(cols[5], 'last_offset', allow_negative=True, ceil_bound=False)
    rms_offset_ns = _decimal_sec_to_ns(cols[6], 'rms_offset', allow_negative=False, ceil_bound=True)
    freq_ppm = _finite_float(cols[7], 'frequency')
    resid_ppm = _finite_float(cols[8], 'residual_freq')
    skew_ppm = _finite_float(cols[9], 'skew')
    if skew_ppm < 0.0:
        raise ChronyParseError('NEGATIVE_SKEW')
    root_delay_ns = _decimal_sec_to_ns(cols[10], 'root_delay', allow_negative=False, ceil_bound=True)
    root_disp_ns = _decimal_sec_to_ns(cols[11], 'root_dispersion', allow_negative=False, ceil_bound=True)
    update_interval_s = _finite_float(cols[12], 'update_interval')
    if update_interval_s < 0.0:
        raise ChronyParseError('NEGATIVE_UPDATE_INTERVAL')

    leap = cols[13]
    if leap not in ('Normal', 'Insert second', 'Delete second', 'Not synchronised'):
        raise ChronyParseError(f'UNKNOWN_LEAP_STATUS:{leap}')

    return ChronyTracking(
        reference_id=ref_id,
        reference_name=cols[1],
        stratum=stratum,
        ref_time_epoch_s=ref_time_s,
        system_time_ns=sys_time_ns,
        last_offset_ns=last_offset_ns,
        rms_offset_ns=rms_offset_ns,
        frequency_ppm=freq_ppm,
        residual_freq_ppm=resid_ppm,
        skew_ppm=skew_ppm,
        root_delay_ns=root_delay_ns,
        root_dispersion_ns=root_disp_ns,
        update_interval_s=update_interval_s,
        leap_status=leap,
    )


def query_chronyc_tracking(timeout_s: float = 0.5) -> ChronyTracking:
    """로컬 chronyd에 chronyc -c tracking을 질의한다. 타임아웃/미설치/오류 시 예외 발생."""
    try:
        proc = subprocess.run(
            ['chronyc', '-c', 'tracking'],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise ChronyParseError(f'CHRONYC_EXEC_FAILED:{type(exc).__name__}') from exc
    if proc.returncode != 0:
        raise ChronyParseError(f'CHRONYC_RC_{proc.returncode}')
    return parse_chronyc_csv(proc.stdout)
