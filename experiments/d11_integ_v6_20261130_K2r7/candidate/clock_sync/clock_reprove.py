"""[T-A, 2026-11-30 사용자 승인] 시계 '증명 실패'를 영구 래치하지 않고, 다시 증명될 때까지 닫아 두는 판정(ROS 없음).

용어
  래치(latch)  : 한 번 실패하면 원인이 사라져도 프로세스를 다시 시작하기 전까지 풀리지 않는 차단.
  증명 실패    : 시계가 틀렸다는 증거가 아니라, 맞다고 증명할 증거가 모자란 상태(무선 왕복 지연이 길어 오차 구간이 넓어짐, 증거가 끊김).
  동기 이상    : 시계·동기 원천·신원·감시기 자체에 문제가 있다는 증거(step, 원천 변경, chrony 이상, 인증 실패 등). 기존대로 영구 래치.
바꾸지 않는 것: 20 ms 한도, 오차 계산식, chrony 기준 시각 상한, 감시기의 래치 조건. 이 모듈은 '소비 측이 어떤 실패를 영구 래치할지'만 정한다.
닫혀 있는 동안: ok=False 이므로 소비 측(central_net)은 권한을 거두고 센서 표본을 버리며 새 승인을 받지 않는다(기존 동작).
다시 열린 뒤: 아무것도 자동으로 재개하지 않는다. 이전 승인은 무효이고 운영자가 새로 arm 해야 한다.
단위: *_ns [ns], hold_s [s].
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

from sync_monitor import CLOCK_LIMIT_NS, IndependentSyncWatchdog

PROBE_PERIOD_S = 0.5                 # clock_link.HEALTH_PERIOD_S 와 같은 값(시험에서 일치를 확인한다)
PREFIX = 'CLOCK_REPROVING:'          # 닫혀 있는 동안 '정상으로 돌아왔지만 아직 시간이 차지 않음'을 알리는 사유 머리말
# 승인값(2026-11-30): 연속 정상 10 s. 이보다 짧게 쓰면 실차 프로파일에서 시작을 거부한다(호출자 책임).
APPROVED_HOLD_S = 10.0
# 'Edge 상태 보고만 끊기고 프로브 응답은 온다'가 마지막 정상 상태 이후 합해서 이 시간에 이르면 통신 공백이 아니라 LIMO 쪽
# 보고·chrony 이상으로 본다. 감시기의 보고 만료(2 s) 뒤부터 세므로 실제 허용되는 보고 공백은 마지막 보고부터 약 4 s다.
HEALTH_ONLY_LIMIT_NS = 2_000_000_000
# 프로브 응답의 나이가 이보다 작으면 '링크는 살아 있다'로 본다(프로브 주기 0.5 s의 두 배).
PROBE_ALIVE_NS = 1_000_000_000


def hold_problem(hold_s: float, real_profile: bool) -> Optional[str]:
    """실행 인자 검사. 0 = 끔. 실차 프로파일에서는 승인값(10 s)보다 짧은 설정을 거부한다(닫혀 있는 시간을 줄이는 것은 완화)."""
    if not math.isfinite(hold_s) or hold_s < 0:
        return 'CLOCK_REPROVE_HOLD_INVALID:%r' % hold_s
    if hold_s and real_profile and hold_s < APPROVED_HOLD_S:
        return 'CLOCK_REPROVE_HOLD_BELOW_APPROVED:%g<%g' % (hold_s, APPROVED_HOLD_S)
    return None


def _ints(status: Dict[str, Any], *keys: str) -> Optional[Tuple[int, ...]]:
    values = tuple(status.get(k) for k in keys)
    return values if all(type(v) is int for v in values) else None


def proof_failure(status: Dict[str, Any]) -> bool:
    """이 실패 상태가 '증명 실패'인가. 알 수 없으면 False(= 영구 래치, 닫히는 쪽).

    CLOCK_OFFSET_EXCEEDS_LIMIT 은 세 가지를 모두 만족해야 한다.
      ① chrony 상한(B)은 한도 안  ② 프로브 오차 구간 [lo, hi]가 ±20 ms와 겹침(구간 전체가 밖이면 실제 어긋남)
      ③ 그 구간 때문에 한도를 넘음(max(|lo|, |hi|) > 20 ms)
    """
    if status.get('latched_fault'):
        return False
    reason = status.get('reason')
    if reason == 'CLOCK_PROBE_EXPIRED':
        return True
    if reason == 'EDGE_HEALTH_EXPIRED':
        return True                       # 통신 공백인지 LIMO 보고 이상인지는 지속 시간으로 가른다(아래 감시기)
    if reason != 'CLOCK_OFFSET_EXCEEDS_LIMIT':
        return False
    values = _ints(status, 'bound_lo_ns', 'bound_hi_ns', 'chrony_worst_ns')
    if values is None:
        return False
    lo, hi, chrony = values
    if chrony > CLOCK_LIMIT_NS:
        return False
    if lo > CLOCK_LIMIT_NS or hi < -CLOCK_LIMIT_NS:
        return False
    return max(abs(lo), abs(hi)) > CLOCK_LIMIT_NS


class ReprovingWatchdog(IndependentSyncWatchdog):
    """IndependentSyncWatchdog + '증명 실패는 닫아 두기만 한다'. 감시기 만료·재시작·그 밖의 실패는 부모 규칙대로 영구 래치.

    다시 열리는 조건: 마지막 실패 뒤 정상 상태가 끊김 없이 이어지고, 서로 다른 새 프로브가 hold_s/0.5개 이상이며, 첫 새 프로브부터
    hold_s 가 지남. 중간에 실패가 하나라도 오면 처음부터 다시 센다.
    """

    def __init__(self, max_monitor_age_s: float, hold_s: float):
        if not (isinstance(hold_s, (int, float)) and math.isfinite(hold_s) and hold_s > 0):
            raise ValueError('BAD_REPROVE_HOLD')
        super().__init__(max_monitor_age_s=max_monitor_age_s)
        self.hold_ns = int(hold_s * 1e9)
        self.need = max(1, math.ceil(hold_s / PROBE_PERIOD_S))
        self.interrupted: Optional[str] = None       # 닫힌 첫 사유(None = 닫혀 있지 않음)
        self.cuts = 0                                # 열린 상태에서 닫힌 횟수(관측용, 상한 없음: 열 때마다 사람이 다시 승인한다)
        self._health_only_ns = 0                     # 마지막 정상 이후 '프로브 생존 + Edge 보고 만료' 누적
        self._health_prev: Optional[int] = None
        self._anomaly_base: Optional[int] = None     # 마지막 정상 상태에서 본 동기 이상 누적값
        self._restart_count()

    def reset(self) -> None:
        super().reset()
        self.interrupted, self.cuts, self._anomaly_base = None, 0, None
        self._health_only_ns, self._health_prev = 0, None
        self._restart_count()

    def _restart_count(self) -> None:
        self._count, self._since, self._probe_seq = 0, None, None

    def _latches(self, status: Dict[str, Any]) -> bool:
        return not proof_failure(status)

    def on_monitor_status(self, status: Dict[str, Any], rx_mono_ns: int) -> None:
        before = self.last_seq
        super().on_monitor_status(status, rx_mono_ns)
        if self.latched_reason is not None or self.last_seq == before:
            return                                    # 이미 래치됐거나 옛 상태를 다시 읽음
        anomalies = status.get('anomaly_count')
        if self.had_ok and self._anomaly_base is not None and type(anomalies) is int and anomalies > self._anomaly_base:
            # 한 번 정상이 된 뒤 표본에서 동기 이상을 봤다. 만료에 가려졌거나 이미 사라졌어도 '실제 이상'이므로 영구 래치.
            self.latched_reason = 'SYNC_ANOMALY:%s' % status.get('anomaly')
            return
        if status.get('ok'):
            if type(anomalies) is int:
                self._anomaly_base = anomalies
            self._health_only_ns, self._health_prev = 0, None
            probe = status.get('probe_seq')
            if self.interrupted is not None and type(probe) is int and probe != self._probe_seq:
                if self._probe_seq is None:
                    self._since = rx_mono_ns             # 시간은 닫힌 뒤 첫 정상 프로브부터 잰다
                self._probe_seq = probe
                self._count += 1
            return
        if not self.had_ok:
            return                                    # 한 번도 정상이 아니었다: 열린 적이 없으므로 닫힘 기록도 없다
        reason = str(status.get('reason') or 'SYNC_MONITOR_REPORTED_FAIL')
        age = status.get('probe_age_ns')
        if reason == 'EDGE_HEALTH_EXPIRED' and (type(age) is not int or age < PROBE_ALIVE_NS):
            if self._health_prev is not None:
                self._health_only_ns += rx_mono_ns - self._health_prev
            self._health_prev = rx_mono_ns
            if self._health_only_ns >= HEALTH_ONLY_LIMIT_NS:
                self.latched_reason = 'EDGE_HEALTH_LOST_WITH_LIVE_PROBE'
                return
        else:
            self._health_prev = None                  # 누적값은 정상 상태에서만 0으로(프로브가 끊겼다 이어져도 계속 센다)
        if self.interrupted is None:
            self.interrupted = reason
            self.cuts += 1
        self._restart_count()

    def check(self, now_mono_ns: int) -> Tuple[bool, str]:
        ok, reason = super().check(now_mono_ns)       # 래치·감시기 만료(영구)·지금 상태의 실패
        if not ok or self.interrupted is None:
            return ok, reason
        if self._count >= self.need and now_mono_ns - self._since >= self.hold_ns:
            self.interrupted = None
            return True, 'OK'
        return False, PREFIX + self.interrupted
